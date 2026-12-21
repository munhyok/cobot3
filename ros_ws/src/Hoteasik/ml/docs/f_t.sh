  python evaluation/visualize.py --weights $STRAWBERRY_ML_DATA/runs/train/E0_S2_seed0/weights/best.pt \
    --data $STRAWBERRY_ML_DATA/datasets/s2_kpt.yaml --split val --gt --max 50 2>&1 | tee $STRAWBERRY_ML_DATA/logs/vis_E0_val.log
  # 결과 이미지는 $STRAWBERRY_ML_DATA/metrics/vis/E0_S2_seed0_s2_kpt_val/에 저장됩니다.

