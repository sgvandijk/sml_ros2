// Replaces a focus drawing, moving each state from where it was before. A
// neighbour that becomes active thereby moves into place as a card.

const KINDS = ["data-card", "data-source", "data-target"] as const;
type Kind = (typeof KINDS)[number];

// Where a state may come from, in order of preference
const ORIGINS: Record<Kind, Kind[]> = {
  "data-card": ["data-card", "data-target", "data-source"],
  "data-source": ["data-source", "data-card"],
  "data-target": ["data-target"],
};

const OPTIONS = { duration: 500, easing: "cubic-bezier(.3,.7,.2,1)" };

export function replaceAnimated(svg: SVGSVGElement, content: string): void {
  const before = positions(svg);
  svg.innerHTML = content;
  if (before.size === 0 || matchMedia("(prefers-reduced-motion: reduce)").matches) {
    return;
  }
  for (const kind of KINDS) {
    for (const element of svg.querySelectorAll(`[${kind}]`)) {
      const state = element.getAttribute(kind);
      const origin = ORIGINS[kind].map((from) => before.get(`${from} ${state}`)).find(Boolean);
      if (origin) {
        const { x, y } = positionOf(element);
        const start = `translate(${origin.x - x}px, ${origin.y - y}px)`;
        element.animate([{ transform: start }, { transform: "none" }], OPTIONS);
      } else {
        element.animate([{ opacity: 0 }, { opacity: 1 }], OPTIONS);
      }
    }
  }
  for (const line of svg.querySelectorAll(".line")) {
    line.animate([{ opacity: 0 }, { opacity: 0, offset: 0.5 }, { opacity: 1 }], OPTIONS);
  }
}

function positions(svg: SVGSVGElement): Map<string, { x: number; y: number }> {
  return new Map(
    KINDS.flatMap((kind) =>
      [...svg.querySelectorAll(`[${kind}]`)].map(
        (element) => [`${kind} ${element.getAttribute(kind)}`, positionOf(element)] as const,
      ),
    ),
  );
}

function positionOf(element: Element): { x: number; y: number } {
  const box = element.querySelector(".box");
  return { x: Number(box?.getAttribute("x")), y: Number(box?.getAttribute("y")) };
}
