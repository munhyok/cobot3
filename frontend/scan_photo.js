// 스캔 사진에서 목표 딸기를 찾아 확대한다.
//
// 스캔 사진에는 목표 딸기에 초록 박스가 그려져 있다. 세션에 따라 빨강과 파랑이 뒤바뀐 채 저장된 사진이 있는데
// 박스 색은 같으므로, 사진에 진한 파랑이 진한 빨강보다 많으면(온실에 그런 파란 물체는 없다) 뒤바뀐 것으로 보고 되돌린다.

const BOX_COLOR = [80, 230, 40];
const COLOR_TOL = 14;
const MIN_EDGE_PX = 12;
const CROP_SCALE = 4.5; // 박스 크기의 몇 배를 보여줄지
const MIN_CROP_PX = 110;

// 박스 아래 변(초록이 길게 이어진 가장 아래 줄)을 찾고, 왼쪽 변을 따라 위로 올라가 높이를 구한다
function findBox({ data, width, height }, color) {
  const isBox = (x, y) => {
    const i = (y * width + x) * 4;
    return color.every((c, k) => Math.abs(data[i + k] - c) <= COLOR_TOL);
  };
  let bottom = null;
  for (let y = height - 1; y >= 0 && !bottom; y--) {
    for (let x = 0, run = 0; x <= width; x++) {
      if (x < width && isBox(x, y)) run++;
      else {
        if (run >= MIN_EDGE_PX && run > (bottom?.w ?? 0)) bottom = { x: x - run, y, w: run };
        run = 0;
      }
    }
  }
  if (!bottom) return null;
  const onLeftEdge = (y) => [0, 1, 2, 3].some((dx) => isBox(bottom.x + dx, y));
  let top = bottom.y;
  while (top > 0 && onLeftEdge(top - 1)) top--;
  return { x: bottom.x, y: top, w: bottom.w, h: bottom.y - top + 1 };
}

function isSwapped({ data }) {
  let red = 0;
  let blue = 0;
  for (let i = 0; i < data.length; i += 4) {
    const [r, g, b] = [data[i], data[i + 1], data[i + 2]];
    const drawn = g < 15 && ((r > 240 && b < 15) || (b > 240 && r < 15)); // 사진에 그려 넣은 순수한 빨강·파랑 선
    if (drawn) continue;
    if (r > 60 && r > 1.8 * Math.max(g, b)) red++;
    if (b > 60 && b > 1.8 * Math.max(g, r)) blue++;
  }
  return blue > red;
}

// 돌려주는 값: { full: 색을 바로잡은 사진 canvas, crop: 확대할 영역 | null }
export async function loadScan(url) {
  const res = await fetch(url);
  if (!res.ok) throw new Error(`HTTP ${res.status}`);
  const bitmap = await createImageBitmap(await res.blob());
  const full = document.createElement("canvas");
  full.width = bitmap.width;
  full.height = bitmap.height;
  const ctx = full.getContext("2d", { willReadFrequently: true });
  ctx.drawImage(bitmap, 0, 0);
  const image = ctx.getImageData(0, 0, full.width, full.height);

  const box = findBox(image, BOX_COLOR);
  if (isSwapped(image)) {
    for (let i = 0; i < image.data.length; i += 4) {
      [image.data[i], image.data[i + 2]] = [image.data[i + 2], image.data[i]];
    }
    ctx.putImageData(image, 0, 0);
  }
  return { full, crop: box && cropAround(box, full) };
}

function cropAround(box, { width, height }) {
  const h = Math.min(height, Math.max(MIN_CROP_PX, Math.max(box.w, box.h) * CROP_SCALE));
  const w = Math.min(width, (h * width) / height);
  const clamp = (v, max) => Math.max(0, Math.min(max, v));
  return { x: clamp(box.x + box.w / 2 - w / 2, width - w), y: clamp(box.y + box.h / 2 - h / 2, height - h), w, h };
}

export function drawScan(canvas, source, area) {
  const { x, y, w, h } = area ?? { x: 0, y: 0, w: source.width, h: source.height };
  canvas.width = 1280;
  canvas.height = Math.round((1280 * h) / w);
  const ctx = canvas.getContext("2d");
  ctx.imageSmoothingQuality = "high";
  ctx.drawImage(source, x, y, w, h, 0, 0, canvas.width, canvas.height);
}
