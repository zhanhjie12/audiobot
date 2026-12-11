import { esc } from "../ui.js";

// 地图单位为米，y 轴向上；SVG 的 y 轴向下，因此投影只翻转 y。
// 保留原始坐标，再由 SVG clipPath 裁剪，不能把地图外的实体挤到围栏边缘。
export const MAP = { cx: 360, cy: 230, scale: 45, min: -4, max: 4 };

const finite = (value) => typeof value === "number" && Number.isFinite(value);
const fixed = (value) => value.toFixed(2);

export function mapPoint(point = {}) {
  const valid = finite(point?.x) && finite(point?.y);
  return {
    x: valid ? MAP.cx + point.x * MAP.scale : MAP.cx,
    y: valid ? MAP.cy - point.y * MAP.scale : MAP.cy,
    valid,
    outside: valid && (point.x < MAP.min || point.x > MAP.max || point.y < MAP.min || point.y > MAP.max),
  };
}

/** 设备文本仅用于标签；几何只接受有限数值，避免 null/布尔值被转换成真实的 0。 */
export function normalizeObstacles(values) {
  if (!Array.isArray(values)) return [];
  const result = [];
  const ids = new Set();
  for (const item of values.slice(0, 100)) {
    if (!item || !finite(item.x) || !finite(item.y)) continue;
    if (Math.abs(item.x) > 100000 || Math.abs(item.y) > 100000) continue;
    if (typeof item.id !== "string" || !item.id.trim() || ids.has(item.id)) continue;
    const common = {
      id: item.id,
      label: typeof item.label === "string" && item.label.trim() ? item.label.trim().slice(0, 64) : item.id.slice(0, 64),
      x: item.x, y: item.y,
    };
    if (item.shape === "circle" && finite(item.radius) && item.radius > 0 && item.radius <= 10000) {
      result.push({ ...common, shape: "circle", radius: item.radius });
    } else if (item.shape === "box" && finite(item.width) && finite(item.height)
      && item.width > 0 && item.height > 0 && item.width <= 10000 && item.height <= 10000) {
      result.push({ ...common, shape: "box", width: item.width, height: item.height });
    } else continue;
    ids.add(item.id);
  }
  return result;
}

/**
 * 求车体参考点到轴对齐实体占地的最短距离。落入占地内部时返回 0，表示重叠。
 * 这是地图几何测距，不等同于激光雷达到车体外沿的净空，不能取代底盘避障。
 */
export function nearestSurface(pose, obstacle) {
  if (!finite(pose?.x) || !finite(pose?.y)) return null;
  if (obstacle.shape === "circle") {
    const dx = pose.x - obstacle.x;
    const dy = pose.y - obstacle.y;
    const length = Math.hypot(dx, dy);
    if (length <= obstacle.radius) return { x: pose.x, y: pose.y, distance: 0 };
    return {
      x: obstacle.x + dx / length * obstacle.radius,
      y: obstacle.y + dy / length * obstacle.radius,
      distance: length - obstacle.radius,
    };
  }
  const x = Math.max(obstacle.x - obstacle.width / 2, Math.min(obstacle.x + obstacle.width / 2, pose.x));
  const y = Math.max(obstacle.y - obstacle.height / 2, Math.min(obstacle.y + obstacle.height / 2, pose.y));
  return { x, y, distance: Math.hypot(pose.x - x, pose.y - y) };
}

function tone(distance) {
  if (!Number.isFinite(distance)) return "unknown";
  return distance < .5 ? "danger" : distance < 1 ? "warning" : "clear";
}

function dimensions(obstacle) {
  return obstacle.shape === "circle"
    ? `直径 ${fixed(obstacle.radius * 2)} m`
    : `${fixed(obstacle.width)} × ${fixed(obstacle.height)} m`;
}

function visible(obstacle) {
  const halfX = obstacle.shape === "circle" ? obstacle.radius : obstacle.width / 2;
  const halfY = obstacle.shape === "circle" ? obstacle.radius : obstacle.height / 2;
  return obstacle.x + halfX >= MAP.min && obstacle.x - halfX <= MAP.max
    && obstacle.y + halfY >= MAP.min && obstacle.y - halfY <= MAP.max;
}

/** 分面、封箱胶带、圆柱顶面与隔离栏条纹都画在真实占地内，不扩大障碍尺寸。 */
function entityMarkup(obstacle, nearest, surface) {
  const p = mapPoint(obstacle);
  const distance = surface?.distance;
  const description = `${obstacle.label}，中心 (${fixed(obstacle.x)}, ${fixed(obstacle.y)}) m，${dimensions(obstacle)}`;
  let geometry;
  let labelY;
  if (obstacle.shape === "circle") {
    const r = obstacle.radius * MAP.scale;
    geometry = `<circle class="obstacle-footprint" r="${r}"/>
      <ellipse class="obstacle-face" cy="${-r * .32}" rx="${r * .78}" ry="${r * .32}"/>
      <path class="obstacle-detail" d="M${-r * .78},${-r * .32}v${r * .65}M${r * .78},${-r * .32}v${r * .65}"/>`;
    labelY = -r - 9;
  } else {
    const w = obstacle.width * MAP.scale;
    const h = obstacle.height * MAP.scale;
    const inset = Math.min(w, h) * .16;
    const barrier = /barrier|fence|rail|隔离|栏杆|围挡/i.test(`${obstacle.id} ${obstacle.label}`);
    geometry = `<rect class="obstacle-footprint" x="${-w / 2}" y="${-h / 2}" width="${w}" height="${h}" rx="${Math.min(2, inset)}"/>`;
    if (barrier) {
      geometry += `<rect class="obstacle-stripes" x="${-w / 2 + inset}" y="${-h / 2 + inset}" width="${w - inset * 2}" height="${h - inset * 2}" fill="url(#obstacle-stripes)"/>
        <path class="obstacle-detail" d="M${-w * .35},${-h / 2}v${h}M${w * .35},${-h / 2}v${h}"/>`;
    } else {
      geometry += `<path class="obstacle-face" d="M${-w / 2},${h / 2 - inset}h${w}v${inset}h${-w}Z"/>
        <path class="obstacle-detail" d="M0,${-h / 2}v${h - inset}M${-w / 2},${h / 2 - inset}h${w}"/>
        <path class="obstacle-tape" d="M${-inset / 2},${-h / 2}h${inset}v${h - inset}h${-inset}Z"/>`;
    }
    labelY = -h / 2 - 9;
  }
  return `<g class="obstacle-entity ${tone(distance)}${nearest ? " nearest" : ""}" transform="translate(${p.x} ${p.y})">
    <title>${esc(description)}${nearest ? "；最近实体" : ""}</title>${geometry}
    <text class="obstacle-label" y="${labelY}" text-anchor="middle">${esc(obstacle.label)}</text>
  </g>`;
}

/** 纯函数输出让切换设备/空数组每次都重建图层，不会遗留上一辆车的障碍。 */
export function buildObstacleScene(robotState = {}, { offline = false, stale = false } = {}) {
  const source = ["simulation", "telemetry"].includes(robotState.obstacle_source)
    ? robotState.obstacle_source : "unavailable";
  const reported = source !== "unavailable" && Array.isArray(robotState.obstacles);
  const obstacles = reported ? normalizeObstacles(robotState.obstacles) : [];
  const entries = obstacles.map((obstacle) => ({ obstacle, surface: nearestSurface(robotState.pose, obstacle) }));
  const nearest = entries.filter((entry) => entry.surface).reduce((best, entry) => (
    !best || entry.surface.distance < best.surface.distance ? entry : best
  ), null);
  const shown = entries.filter((entry) => visible(entry.obstacle));
  const expired = offline || stale;
  const suffix = offline ? " · 离线快照" : stale ? " · 遥测已过期" : "";
  const sourceLabel = !reported ? "等待障碍位置" : `${source === "simulation" ? "演示障碍" : "设备上报"}${suffix}`;
  let caption = !reported ? "未上传障碍位置；仅有测距值时无法确定实体的位置与形状。"
    : !obstacles.length ? (robotState.obstacles.length ? "没有有效的障碍实体，请检查位置与尺寸数据。" : "当前上报 0 个实体；不代表传感器已确认周围无障碍。")
      : "虚线为车体参考点到实体占地的地图距离；真实避障以传感器为准。";
  if (expired && obstacles.length) caption = `保留最后一次障碍快照，不代表当前环境。${caption}`;
  if (obstacles.length > shown.length) caption += ` ${obstacles.length - shown.length} 个实体位于地图显示范围外。`;
  const pose = mapPoint(robotState.pose);
  let distanceSvg = "";
  // 地图外的车不画测距，避免只有一段从边缘伸出的线让人误读成边缘车辆。
  if (nearest && pose.valid && !pose.outside) {
    const edge = mapPoint(nearest.surface);
    const midX = (pose.x + edge.x) / 2;
    const midY = (pose.y + edge.y) / 2 - 12;
    distanceSvg = `<g class="obstacle-measure ${tone(nearest.surface.distance)}">
      <path d="M${pose.x},${pose.y}L${edge.x},${edge.y}"/>
      <circle cx="${edge.x}" cy="${edge.y}" r="3"/>
      <text x="${midX}" y="${midY}" text-anchor="middle">${expired ? "快照 " : ""}${fixed(nearest.surface.distance)} m${nearest.surface.distance === 0 ? " · 重叠" : ""}</text>
    </g>`;
  }
  return {
    svg: shown.map(({ obstacle, surface }) => entityMarkup(obstacle, nearest?.obstacle.id === obstacle.id, surface)).join(""),
    distanceSvg, sourceLabel, caption, expired,
    countLabel: `${obstacles.length} 个实体`,
    list: entries.map(({ obstacle, surface }) => `<li class="obstacle-chip ${tone(surface?.distance)}${nearest?.obstacle.id === obstacle.id ? " nearest" : ""}">
      <i aria-hidden="true"></i><span>${esc(obstacle.label)}</span><small>${esc(dimensions(obstacle))}</small>
      <span class="obstacle-coordinates">(${fixed(obstacle.x)}, ${fixed(obstacle.y)}) m</span>
    </li>`).join(""),
  };
}
