# Traffic-sign dataset

This folder contains the project's locally collected real-image samples. The
training notebook also downloads public sign and background datasets and builds
a synthetic YOLO dataset. See
[`test_4_improvement_v3_4_6_bgmix.ipynb`](../src/training/test_4_improvement_v3_4_6_bgmix.ipynb)
for the complete preparation, training, and evaluation workflow.

## Detection classes

The notebook uses five classes. The class ID is the row order used in its
YOLO labels:

| Class ID | Class |
|---:|---|
| 0 | `turn_left` |
| 1 | `turn_right` |
| 2 | `stop` |
| 3 | `go_ahead` |
| 4 | `no_entry` |

## Training data sources

### Sign crops

The notebook combines sign crops from these sources:

- [GTSRB German Traffic Sign Recognition Benchmark](https://www.kaggle.com/datasets/meowmeowmeowmeowmeow/gtsrb-german-traffic-sign):
  the primary source for all five classes.
- [Tuan AI Traffic Signs](https://www.kaggle.com/datasets/tuanai/traffic-signs-dataset):
  additional crops for `turn_left`, `turn_right`, `go_ahead`, and `no_entry`.
- [Stop Sign Dataset](https://www.kaggle.com/datasets/studywarriors/stop-sign-dataset):
  additional `stop` crops.

Other GTSRB signs are also used as unlabelled distractors. They appear in
synthetic images without target-class boxes, teaching the detector to ignore
signs outside the five classes.

### Backgrounds

Sign crops are composited onto background photographs from:

- Frames extracted from the project's own robot-camera or track videos.
- Optional user-provided outdoor or roadside photographs in `outdoor_photos/`.
- [Intel Image Classification](https://www.kaggle.com/datasets/puneet6060/intel-image-classification).
- [Cityscapes Image Pairs](https://www.kaggle.com/datasets/dansbecker/cityscapes-image-pairs), using the street-photo half of each image.

The notebook varies sign scale, perspective, lighting, image quality, and
partial occlusion when generating images. It also creates images with
unlabelled distractors and images with no target sign.

## Project-collected real images

The project images are organized by their role in the workflow:

| Folder | Contents | Intended use |
|---|---|---|
| [`real_neg/`](real_neg/) | 18 photos of non-target signs and roadside scenes, including parking, roadwork, speed-limit, pedestrian-crossing, and warning signs. | Training negatives. They contain no target-class box and are paired with empty YOLO label files so the model learns not to classify other signs as one of the five target classes. |
| [`real_sanity/`](real_sanity/) | 11 target-sign photos: 3 in `stop/` and 8 in `turn_left/`. | A separate, small real-photo set for manual sanity checks. |
| [`real_test/`](real_test/) | 9 photos in `none/`, including railroad-crossing, school-zone, and warning scenes. | Held-out real-photo negative examples for checking false detections. Keep these out of training. |

`real_sanity/` is kept separate from the notebook's generated train, validation,
and test splits. The notebook's real-photo evaluation uses `real_test/<class>/`
folders; `real_test/none/` contains the project's current negative examples.

The notebook can also use additional robot-camera sign photos organized as
`real_raw/<class>/` and optional clean sign crops as `crops_real/<class>/`.
Labeled real sign photos are divided into training and validation data, while
`real_test/` remains held out. Real negative photos from `real_neg/` are added
to training with empty labels.

## Generated dataset and labels

The notebook builds the synthetic dataset under `dataset/` with this structure:

```text
dataset/
  images/
    train/
    val/
    test/
    test_hard/
  labels/
    train/
    val/
    test/
    test_hard/
  data.yaml
  data_hard.yaml
```

The default generator configuration creates 8,000 synthetic images split 70%
for training, 20% for validation, and 10% for testing (5,600 / 1,600 / 800),
plus 400 additional `test_hard` images. Optional real training and validation
images and real negative training images are added separately, so final split
counts depend on which local data is available. The notebook trains at an image
size of 640.

Each image has a corresponding YOLO text label file. A labeled row contains
`class_id x_center y_center width height`, with coordinates normalized to the
image dimensions. Negative images use an empty label file.

## Downloading and preparing data

Public Kaggle datasets are downloaded by the notebook with `kagglehub`; they
are not included in this repository. Configure Kaggle access on the machine
running the notebook, then run its data-preparation cells before training.

The local real-image folders listed above are stored beneath `dataset/`. When
running the notebook from the repository root, point its `REAL_NEG` and
`REAL_TEST` inputs to `dataset/real_neg/` and `dataset/real_test/`.
