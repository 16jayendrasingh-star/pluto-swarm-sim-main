/**
 * Design tokens for code that cannot read CSS variables (SVG fills, three.js materials).
 * Same values as the :root tokens in styles.css: change both together.
 *
 * SERIES is the fixed categorical order of the dataviz palette (never cycled, never re-ranked): drone n always gets
 * SERIES[n-1]. Every chart and the arena also carry direct D1..Dn labels, so identity never rests on colour alone.
 */
export const SERIES: readonly string[] = ['#257de0', '#f47230', '#00b894', '#f2a600', '#ee7fac', '#008a17', '#6a4ce2', '#ec4647'];

/** Drone identity colours = the series order. */
export const DRONE_COLORS: readonly string[] = SERIES;

export function droneColor(index: number): string {
  return DRONE_COLORS[index % DRONE_COLORS.length]!;
}

export const UI = {
  bg: '#06101d',
  panel: '#0b1626',
  panel2: '#0e1b2e',
  grid: '#1b2b42', // = --line
  axis: '#2a3d58', // = --line-2
  text: '#e6edf6',
  muted: '#93a4bb',
  faint: '#7d90ae',
  accent: '#a9c4e8',
  warning: '#f0b44c',
  danger: '#ff6b6b',
  brand: '#7fd6ec',
} as const;

/** 3-D scene colours (arena floor, fences, lights, drone body). */
export const SCENE = {
  floor: '#0a1626',
  gridMajor: '#16263b',
  gridMinor: '#122033',
  arenaEdge: '#3a5578',
  geofence: '#55698a',
  floorPath: '#8ea3bf',
  skyLight: '#cfe0ff',
  groundLight: '#0a1424',
  fillLight: '#9fb8ff',
  marker: '#dfe8f3',
  body: '#20252d',
  bodyTrim: '#2b313a',
  rotor: '#9aa3ad',
} as const;
