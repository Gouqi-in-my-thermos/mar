import torch
import torch.nn as nn
import torch.optim as optim
import numpy as np
import logging


class BasePoseModel(nn.Module):
    def __init__(self, poses, start_iter=0, pose_toggle_interval=10000):
        super().__init__()
        # 1. Get initial data dimensions
        num_frames = poses.shape[0]
        device = "cuda"

        # 2. Convert rotation and translation to embeddings (sparse)
        self.rots_table = nn.Embedding(num_frames, 9, sparse=True).to(device)
        self.trans_table = nn.Embedding(num_frames, 3, sparse=True).to(device)

        # 3. Initialize weights
        with torch.no_grad():
            self.rots_table.weight.copy_(poses[:, :3, :3].reshape(num_frames, 9))
            self.trans_table.weight.copy_(poses[:, :3, 3])

        self.start_iter = start_iter
        self.pose_toggle_interval = int(pose_toggle_interval)
        self.ref_rots = None
        self.ref_trans = None

    def pose_training_enabled(self, iteration):
        if iteration is None:
            return True
        interval = self.pose_toggle_interval
        if interval <= 0:
            return True
        step = int(iteration) - int(self.start_iter)
        if step < 0:
            step = 0
        # Toggle training on/off every interval steps.
        return (step // interval) % 2 == 0

    def forward(self, batch, iteration):
        frame_id = batch["uid"]  # must be LongTensor
        if frame_id < 0:
            return batch["pose"]
        self.cur_frame_id = frame_id

        train_pose = self.pose_training_enabled(iteration)
        if train_pose:
            rot = self.rots_table(frame_id).view(3, 3)  # [3, 3]
            tran = self.trans_table(frame_id).unsqueeze(-1)  # [3, 1]
        else:
            # Freeze pose updates while still using current values.
            with torch.no_grad():
                rot = self.rots_table(frame_id).view(3, 3)
                tran = self.trans_table(frame_id).unsqueeze(-1)
            rot = rot.detach()
            tran = tran.detach()

        pose = torch.cat([rot, tran], dim=-1)  # [3, 4]

        bottom_row = torch.tensor([0, 0, 0, 1], device=pose.device).reshape(1, 4)
        pose = torch.cat([pose, bottom_row], dim=0)  # [4, 4]
        return pose

    def setup_optimizer(self, opt_cfg):
        # SparseAdam requires a simple param list or groups
        groups = [
            {"params": list(self.rots_table.parameters()), "lr": opt_cfg["rots_lr"]},
            {"params": list(self.trans_table.parameters()), "lr": opt_cfg["trans_lr"]},
        ]

        pose_optimizer = optim.SparseAdam(groups, betas=(0.9, 0.999))

        lambdas = [
            opt_cfg.get("lambda_rots", lambda step: 1.0),
            opt_cfg.get("lambda_trans", lambda step: 1.0),
        ]
        pose_sched = optim.lr_scheduler.LambdaLR(pose_optimizer, lr_lambda=lambdas)

        self.pose_optimizer = pose_optimizer
        return pose_optimizer, pose_sched

    def save_poses(self, save_path):
        rot = self.rots_table.weight.detach().cpu().numpy()
        trans = self.trans_table.weight.detach().cpu().numpy()

        poses = np.concatenate([rot, trans], axis=1)
        # TODO: save corresponding frame_id / view id
        np.savetxt(save_path, poses, fmt="%.6f")
        logging.info("Saved poses to %s", save_path)

    def save_reference(self):
        """Call before optimizer.step() to save snapshot."""
        self.ref_rots = self.rots_table.weight.detach().clone()
        self.ref_trans = self.trans_table.weight.detach().clone()

    def check_updates(self):
        """Call after optimizer.step()."""
        if self.ref_rots is None or self.ref_trans is None:
            print("[Debug] call save_reference() first")
            return

        with torch.no_grad():
            # Find changed rows with a tiny threshold to avoid float noise.
            diff_rots = torch.norm(self.rots_table.weight - self.ref_rots, dim=1) > 1e-9
            diff_trans = (
                torch.norm(self.trans_table.weight - self.ref_trans, dim=1) > 1e-9
            )

            changed_indices = torch.where(diff_rots | diff_trans)[0]

            print(f"Changed Indices: {changed_indices}")
