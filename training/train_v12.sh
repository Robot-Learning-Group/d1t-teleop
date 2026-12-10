#!/bin/bash
# 標準10本(unfold_v1)+5cm遠い11本+5cm近い10本(unfold_v2)の31本で、カラーだけ・カラー+深度を続けて学習する。2026-12-10
cd ~/d1_act
for n in v12_rgb v12_rgbd; do
  .venv/bin/lerobot-train --dataset.repo_id=local/$n --dataset.root=datasets/$n --policy.type=act --policy.device=cuda \
    --policy.push_to_hub=false --output_dir=outputs/$n --job_name=$n --steps=30000 --batch_size=8 --save_freq=15000 --log_freq=500 --num_workers=4 \
    > logs_$n.txt 2>&1
done
echo done > train_v12.done
