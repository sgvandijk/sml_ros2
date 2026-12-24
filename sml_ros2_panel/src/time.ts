import type { Time } from "./messages";

export function secondsBetween(start: Time, end: Time): number {
  return Math.max(0, end.sec - start.sec + (end.nsec - start.nsec) / 1e9);
}

// Short enough for the corner of a card: "42 s", "3:07", "1:02:30"
export function formatDuration(seconds: number): string {
  const total = Math.floor(seconds);
  if (total < 60) {
    return `${total} s`;
  }
  const pad = (value: number) => `${value}`.padStart(2, "0");
  const minutes = Math.floor(total / 60);
  return minutes < 60
    ? `${minutes}:${pad(total % 60)}`
    : `${Math.floor(minutes / 60)}:${pad(minutes % 60)}:${pad(total % 60)}`;
}
