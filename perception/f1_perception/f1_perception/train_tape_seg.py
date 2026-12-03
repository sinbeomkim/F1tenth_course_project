#!/usr/bin/env python3
"""
테이프 분할 모델(LR-ASPP MobileNetV3) 학습 도구. Jetson에서 돌린다.

    ros2 run f1_perception train_tape_seg --train <학습 폴더> --val <평가 폴더> [--out <결과 폴더>]
    ros2 run f1_perception train_tape_seg --train ~/bags/new_train_masks_153412 \
        --val ~/bags/new_val_masks_153613 --config <lane_detection.yaml>

폴더에는 <이름>_image.png(BGR)와 <이름>_mask.png(흰색 = 테이프) 짝이 있고, 모든 장이 같은 크기다.
결과 폴더(기본 ~/models/tape_seg_<MMDD>)에 best.pt, tape_seg.onnx, tape_seg.json(전처리 값과 점수),
preview/를 쓴다. 결과물은 git에 넣지 않는다. 설계: Claude Doc '테이프 분할 모델 설계'.

데이터·전처리·지표 함수는 torch 없이 돈다 (노드가 preprocess를 다시 쓴다). torch는 학습 함수 안에서만 import한다.
"""

import os

import cv2
import numpy as np

MEAN = (0.485, 0.456, 0.406)    # ImageNet (사전학습 backbone과 같게), RGB 순서
STD = (0.229, 0.224, 0.225)


# =====================================================================
# 데이터 (torch 없음)
# =====================================================================

def load_pairs(folder: str) -> list:
    """(<이름>_image.png, <이름>_mask.png) 경로 짝, 이름순. 짝 없는 png가 하나라도 있으면 ValueError."""
    names = sorted(f for f in os.listdir(folder) if f.lower().endswith('.png'))
    images = {f[:-len('_image.png')]: f for f in names if f.endswith('_image.png')}
    masks = {f[:-len('_mask.png')]: f for f in names if f.endswith('_mask.png')}
    keys = sorted(images.keys() & masks.keys())
    used = {images[k] for k in keys} | {masks[k] for k in keys}
    unpaired = [f for f in names if f not in used]
    if unpaired:
        raise ValueError(f'{folder}: 짝이 없는 파일 {len(unpaired)}개: {", ".join(unpaired)} '
                         '(<이름>_image.png와 <이름>_mask.png가 짝이다)')
    return [(os.path.join(folder, images[k]), os.path.join(folder, masks[k])) for k in keys]


def read_pair(image_path: str, mask_path: str) -> tuple:
    """BGR uint8 영상과 bool 마스크. 마스크는 회색조로 읽어 127 초과를 테이프로 본다 (그림 도구의 RGBA·회색 가장자리)."""
    image = cv2.imread(image_path, cv2.IMREAD_COLOR)
    mask = cv2.imread(mask_path, cv2.IMREAD_GRAYSCALE)
    if image is None or mask is None:
        raise ValueError(f'못 읽음: {image_path if image is None else mask_path}')
    if image.shape[:2] != mask.shape:
        raise ValueError(f'크기가 다르다: {os.path.basename(image_path)} {image.shape[1]}x{image.shape[0]}, '
                         f'{os.path.basename(mask_path)} {mask.shape[1]}x{mask.shape[0]}')
    return image, mask > 127


def load_set(folder: str) -> tuple:
    """폴더 전체 → (영상들, 마스크들, 영상 경로들). 장마다 크기가 다르면 ValueError (모델 입력 크기가 하나다)."""
    pairs = load_pairs(folder)
    if not pairs:
        raise ValueError(f'{folder}: <이름>_image.png가 없다')
    images, masks = [], []
    for image_path, mask_path in pairs:
        image, mask = read_pair(image_path, mask_path)
        if images and image.shape != images[0].shape:
            raise ValueError(f'{os.path.basename(image_path)} 크기 {image.shape[1]}x{image.shape[0]}가 '
                             f'첫 장 {images[0].shape[1]}x{images[0].shape[0]}와 다르다')
        images.append(image)
        masks.append(mask)
    return images, masks, [i for i, _ in pairs]


def augment(image: np.ndarray, mask: np.ndarray, rng: np.random.Generator) -> tuple:
    """
    학습용 무작위 변형. 밝기·대비·감마·흐림·잡음은 영상에만, 좌우 뒤집기는 둘 다.
    색상(H)은 ±3만 바꾼다. 크게 바꾸면 노랑이 주황(박스)이 되어 헷갈리게 배운다.
    """
    img = image.astype(np.float32) * rng.uniform(0.7, 1.3)
    mean = img.mean()
    img = (img - mean) * rng.uniform(0.7, 1.3) + mean
    img = 255.0 * (np.clip(img, 0, 255) / 255.0) ** rng.uniform(0.7, 1.4)
    hsv = cv2.cvtColor(np.clip(img, 0, 255).astype(np.uint8), cv2.COLOR_BGR2HSV)
    hsv[..., 0] = ((hsv[..., 0].astype(np.int16) + int(rng.integers(-3, 4))) % 180).astype(np.uint8)
    img = cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR)
    if rng.random() < 0.3:
        img = cv2.GaussianBlur(img, (3, 3), 0)
    img = np.clip(img + rng.normal(0.0, rng.uniform(0.0, 5.0), img.shape), 0, 255).astype(np.uint8)
    if rng.random() < 0.5:
        img, mask = img[:, ::-1].copy(), mask[:, ::-1].copy()
    return img, mask


def preprocess(image_bgr: np.ndarray) -> np.ndarray:
    """BGR uint8 H×W×3 → 모델 입력 float32 3×H×W (RGB, ImageNet 정규화)."""
    rgb = image_bgr[..., ::-1].astype(np.float32) / 255.0
    out = (rgb - np.float32(MEAN)) / np.float32(STD)
    return np.ascontiguousarray(out.transpose(2, 0, 1), dtype=np.float32)


def dataset_iou(preds: list, labels: list) -> float:
    """테이프 IoU를 세트 전체 교집합/합집합으로. 테이프 없는 장이 섞여도 NaN이 없고, 전부 비면 1.0."""
    inter = sum(int(np.count_nonzero(p & l)) for p, l in zip(preds, labels))
    union = sum(int(np.count_nonzero(p | l)) for p, l in zip(preds, labels))
    return 1.0 if union == 0 else inter / union
