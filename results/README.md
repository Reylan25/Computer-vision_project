# Results and testing evidence

The tables and figures below are taken from the saved evaluation outputs in
[`test_4_improvement_v3_4_6_bgmix.ipynb`](../src/training/test_4_improvement_v3_4_6_bgmix.ipynb).
The tracked checkpoint metadata identifies an Ultralytics YOLOv8n detector with
the same five classes and training configuration. These are recorded notebook
results, not a new evaluation run.

## Synthetic object-detection evaluation

Ultralytics validation used image size `640`, confidence `0.001`, and NMS IoU
`0.6`. The mAP values are threshold-free.

| Split | Images | Labeled instances | Precision | Recall | mAP50 | mAP50-95 |
|---|---:|---:|---:|---:|---:|---:|
| `test` | 800 | 888 | 0.909 | 0.845 | 0.926 | 0.830 |
| `test_hard` | 400 | 476 | 0.914 | 0.763 | 0.877 | 0.777 |

### Per-class validation metrics

| Split | Class | Precision | Recall | mAP50 | mAP50-95 |
|---|---|---:|---:|---:|---:|
| `test` | `turn_left` | 0.919 | 0.912 | 0.954 | 0.852 |
| `test` | `turn_right` | 0.881 | 0.795 | 0.910 | 0.821 |
| `test` | `stop` | 0.910 | 0.852 | 0.922 | 0.835 |
| `test` | `go_ahead` | 0.898 | 0.906 | 0.943 | 0.823 |
| `test` | `no_entry` | 0.937 | 0.759 | 0.901 | 0.818 |
| `test_hard` | `turn_left` | 0.900 | 0.786 | 0.876 | 0.753 |
| `test_hard` | `turn_right` | 0.908 | 0.789 | 0.860 | 0.766 |
| `test_hard` | `stop` | 0.944 | 0.857 | 0.944 | 0.847 |
| `test_hard` | `go_ahead` | 0.869 | 0.694 | 0.846 | 0.740 |
| `test_hard` | `no_entry` | 0.951 | 0.690 | 0.860 | 0.780 |

## Confusion matrices

The custom matrices use confidence `0.50` and IoU `0.50`. The accompanying
per-class/micro scores use the same matching rule.

| Split | Micro precision | Micro recall | Micro F1 | Figure |
|---|---:|---:|---:|---|
| `test` | 0.886 | 0.848 | 0.867 | [Confusion matrices](metrics/synthetic_test_confusion_matrices.png) |
| `test_hard` | 0.865 | 0.784 | 0.822 | [Confusion matrices](metrics/synthetic_test_hard_confusion_matrices.png) |

![Synthetic test confusion matrices](metrics/synthetic_test_confusion_matrices.png)

![Synthetic hard-test confusion matrices](metrics/synthetic_test_hard_confusion_matrices.png)

## Sample predictions

![Synthetic test sample predictions](predictions/synthetic_test_examples.png)

![Synthetic hard-test examples with errors highlighted](predictions/synthetic_test_hard_errors.png)

Training and validation curves from the saved notebook output:

![Training curves](metrics/training_curves.png)

## Real negative-image check

The notebook also reviewed 9 images in `real_test/none/` at confidence `0.60`.
Seven produced no command prediction. Two produced false commands:
`prepare_to_stop.jpg` was predicted as `stop` at `0.87`, and
`weight_limit.jpg` as `turn_right` at `0.61`. This is a negative-only
image-level check, not a five-class object-detection evaluation.

![Real negative images with false command predictions](predictions/real_negative_false_alarms.png)

## Reproducing and extending the results

Run the evaluation cells in the training notebook with the documented dataset
and checkpoint to regenerate these outputs. Re-run evaluation whenever the
checkpoint or dataset split changes. Add subsequent final-system test results
and demonstration links here, and index demonstration evidence in
[`../demonstration/README.md`](../demonstration/README.md).
