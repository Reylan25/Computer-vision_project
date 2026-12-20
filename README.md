# Computer Vision Robot

Real-time traffic-sign detection that converts camera frames into stable
movement-command outputs.

## Project information

| Item | Details |
|---|---|
| Project specialization | Traffic Sign Recognition |
| Team members | Albano, Luis Van Dirk; Borac, John Joshua; Carullo, John Wilbert; Regalado, Roger Jr.; Reyes, Reynaldo Jr.; Sabio, Jacob Angel |
| Inference entry point | [`src/testing/testing_laptop.py`](src/testing/testing_laptop.py) |
| Training notebook | [`src/training/test_4_improvement_v3_4_6_bgmix.ipynb`](src/training/test_4_improvement_v3_4_6_bgmix.ipynb) |
| Default model | [`models/test_4_improvement_v3_4_6_bgmix.pt`](models/test_4_improvement_v3_4_6_bgmix.pt) |

## Project description

The application recognizes traffic signs from a live camera stream and maps
stable detections to command letters. It is organized around the
**SEE -> DECIDE -> ACT** workflow:

1. **SEE:** Read and prepare each frame, including optional rotation and
   resizing.
2. **DECIDE:** Use an Ultralytics YOLOv8n detector to identify signs, filter
   detections by confidence, and select the largest command sign in view.
3. **ACT:** Require the same sign in four consecutive frames before emitting
   its mapped command. The default run prints commands as a dry run.

## Software and tools

- Python 3.10 or later
- OpenCV for video input and display
- Ultralytics YOLO with PyTorch for inference
- NumPy and Matplotlib for processing and training/evaluation notebooks
- Jupyter Notebook for dataset preparation and model training

Install the project's Python dependencies from
[`requirements.txt`](requirements.txt).

## Computer-vision method

The training notebook builds an object-detection dataset by compositing sign
crops onto background photographs and writing YOLO bounding-box labels. It
trains a YOLOv8n detector; the live program applies confidence filtering and
temporal smoothing to reduce unstable command changes.

The default runtime settings are a confidence threshold of `0.60`, inference
size `320`, and four consecutive matching frames. The command mapping is:

| Detected class | Command |
|---|---|
| `stop` | `S` |
| `turn_left` | `L` |
| `turn_right` | `R` |
| `go_ahead` | `F` |
| `no_entry` | `N` |

## Dataset overview

The five target classes use the class IDs below in the training labels:

| Class ID | Class |
|---:|---|
| 0 | `turn_left` |
| 1 | `turn_right` |
| 2 | `stop` |
| 3 | `go_ahead` |
| 4 | `no_entry` |

The notebook's default generation settings produce 8,000 synthetic images:
5,600 training, 1,600 validation, and 800 test images, plus 400 additional
`test_hard` images. Optional real training and validation examples can increase
the split totals.

The project's local real-image collections are documented in
[`dataset/README.md`](dataset/README.md): 18 `real_neg` training negatives,
11 `real_sanity` target-sign examples, and 9 held-out `real_test/none`
examples. That guide also lists the public dataset sources, annotation format,
preparation workflow, and access details.

## Setup

From the repository root, create an environment and install dependencies:

```powershell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install --upgrade pip
python -m pip install -r requirements.txt
```

Public training datasets are downloaded by the notebook with `kagglehub`.
Follow its setup cells and the instructions in
[`dataset/README.md`](dataset/README.md) before preparing or retraining the
model.

## Run the application

Start with the default camera source and model:

```powershell
python src\testing\testing.py
```

Choose another camera index, list available camera indexes, or explicitly
select the tracked model:

```powershell
python src\testing\testing.py 1
python src\testing\testing.py --list
python src\testing\testing.py --weights models\test_4_improvement_v3_4_6_bgmix.pt
python src\testing\testing.py --rotate 90
```

Press `q` to quit, `f` to toggle fullscreen, `m` to switch scan/centre mode,
and `r` to rotate the preview.

## Source, model, and project materials

- Live inference: [`src/testing/testing_laptop.py`](src/testing/testing_laptop.py)
- Training and evaluation workflow:
  [`src/training/test_4_improvement_v3_4_6_bgmix.ipynb`](src/training/test_4_improvement_v3_4_6_bgmix.ipynb)
- Dataset sources and preparation: [`dataset/README.md`](dataset/README.md)
- Default trained weights:
  [`models/test_4_improvement_v3_4_6_bgmix.pt`](models/test_4_improvement_v3_4_6_bgmix.pt)
- Results and test-record guidance: [`results/README.md`](results/README.md)
- Demonstration-evidence index: [`demonstration/README.md`](demonstration/README.md)

## Results and demonstration evidence

The repository includes guides for final metrics, sample predictions, and the
required Test 1 and Test 2 videos. Final measured metrics and demonstration
artifacts should be added to [`results/`](results/) and
[`demonstration/`](demonstration/) when available. This README does not claim
performance values or evidence that is not present in the repository.
