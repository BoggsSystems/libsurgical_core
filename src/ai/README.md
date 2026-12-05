# AI Margin Engine & Deep Learning Core

**Frameworks**: NVIDIA TensorRT / PyTorch / ONNX Runtime

### Submodules:
* **`models/`**: 3D Swin UNETR and Multi-Scale Convolutional networks for volumetric margin segmentation and cellular feature extraction.
* **`inference/`**: C++ TensorRT execution runtime utilizing shared CUDA device memory pointers directly from the reconstruction pipeline.
* **`training/`**: Model training scripts, digital pathology augmentation pipelines, and Dice/Focal loss optimization routines.
