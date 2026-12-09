/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

export const JPEG_MAX_WIDTH = 854;
export const JPEG_MAX_HEIGHT = 480;
export const JPEG_QUALITY = 0.7;

export function scaledFrameSize(sourceWidth, sourceHeight) {
  const scale = Math.min(1, JPEG_MAX_WIDTH / sourceWidth, JPEG_MAX_HEIGHT / sourceHeight);
  return {
    width: Math.max(1, Math.round(sourceWidth * scale)),
    height: Math.max(1, Math.round(sourceHeight * scale)),
  };
}
