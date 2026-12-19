# Training and evaluation

The current dataset-preparation, training, and evaluation workflow is in
[`test_4_improvement_v3_4_6_bgmix.ipynb`](test_4_improvement_v3_4_6_bgmix.ipynb).
It prepares sign crops and backgrounds, builds YOLO detection splits, trains a
YOLOv8n model, and evaluates the synthetic and available real-image sets.

Review [`../../dataset/README.md`](../../dataset/README.md) for the target
classes, data sources, annotations, and the project's real-image collections.
The notebook downloads public datasets with KaggleHub and may require Kaggle
access on the machine running it.

The default live-inference checkpoint is
[`../../models/test_4_improvement_v3_4_6_bgmix.pt`](../../models/test_4_improvement_v3_4_6_bgmix.pt).
Recorded evaluation results are listed in
[`../../results/README.md`](../../results/README.md).

The live inference entry point is
[`../testing/testing.py`](../testing/testing.py).
