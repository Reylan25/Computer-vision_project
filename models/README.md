# Trained model

The default live-inference checkpoint is
[`test_4_improvement_v3_4_6_bgmix.pt`](test_4_improvement_v3_4_6_bgmix.pt).
It is an Ultralytics YOLOv8n object-detection model. The live runner loads this
file by default and prints the task and class mapping when it starts.

## Classes

| Class ID | Class |
|---:|---|
| 0 | `turn_left` |
| 1 | `turn_right` |
| 2 | `stop` |
| 3 | `go_ahead` |
| 4 | `no_entry` |

## Using the checkpoint

From the repository root, run the live inference program with the default
checkpoint:

```powershell
python src\testing\testing.py
```

Or specify the checkpoint explicitly:

```powershell
python src\testing\testing.py --weights models\test_4_improvement_v3_4_6_bgmix.pt
```

The runtime uses a confidence threshold of `0.60`, an inference size of `320`,
and requires four consecutive matching frames before it emits a command.

## Training and evaluation

The model was trained from `yolov8n.pt` using the workflow in
[`src/training/test_4_improvement_v3_4_6_bgmix.ipynb`](../src/training/test_4_improvement_v3_4_6_bgmix.ipynb).
Dataset sources, class details, and preparation are documented in
[`dataset/README.md`](../dataset/README.md). Recorded evaluation metrics and
sample predictions are in [`results/README.md`](../results/README.md).
