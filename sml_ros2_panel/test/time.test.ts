import { expect, test } from "vitest";

import { formatDuration, secondsBetween } from "../src/time";

test.each([
  [42.9, "42 s"],
  [187, "3:07"],
  [3750, "1:02:30"],
])("shows %d seconds as %s", (seconds, text) => {
  expect(formatDuration(seconds)).toBe(text);
});

test("never shows a negative time, as after a jump back in a recording", () => {
  expect(secondsBetween({ sec: 5, nsec: 0 }, { sec: 4, nsec: 5e8 })).toBe(0);
});
