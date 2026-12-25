import { findOrigins, keyOf, type Kind, type Shape } from "./moves";

// Replaces a focus drawing, and moves every state from where it was before in
// the given number of seconds, or at once if that is 0
export function replaceAnimated(svg: SVGSVGElement, content: string, seconds: number): void {
  const before = shapesIn(svg);
  const oldLines = new Set(linesIn(svg).map(({ key }) => key));
  svg.innerHTML = content;
  if (seconds === 0 || matchMedia("(prefers-reduced-motion: reduce)").matches) {
    return;
  }
  const after = shapesIn(svg);
  const origins = findOrigins(before, after);
  for (const shape of after) {
    const origin = before.find((old) => keyOf(old) === origins.get(shape));
    if (origin) {
      move(shape, origin, seconds);
    } else {
      appear(shape.element, seconds);
    }
  }
  for (const { element, key } of linesIn(svg)) {
    if (!oldLines.has(key)) {
      appear(element, seconds);
    }
  }
}

type Outline = { x: number; y: number; width: number; height: number };
type DrawnShape = Shape & { element: Element; box: Outline; name: { x: number; y: number } };

function shapesIn(svg: SVGSVGElement): DrawnShape[] {
  const kinds: Kind[] = ["card", "source", "target"];
  return kinds.flatMap((kind) =>
    [...svg.querySelectorAll(`[data-${kind}]`)].map((element) => {
      const read = (part: string, attribute: string) =>
        Number(element.querySelector(part)?.getAttribute(attribute));
      return {
        kind,
        state: element.getAttribute(`data-${kind}`) ?? "",
        of: element.getAttribute("data-of") ?? undefined,
        element,
        box: {
          x: read(".box", "x"),
          y: read(".box", "y"),
          width: read(".box", "width"),
          height: read(".box", "height"),
        },
        name: { x: read(".name", "x"), y: read(".name", "y") },
      };
    }),
  );
}

function linesIn(svg: SVGSVGElement): { element: Element; key: string }[] {
  return [...svg.querySelectorAll(".line")].map((element) => ({
    element,
    key: `${element.getAttribute("data-of")} ${element.getAttribute("d")}`,
  }));
}

// For what only makes sense once everything has moved into place
function appear(element: Element, seconds: number): void {
  const [duration, delay] = [seconds * 350, seconds * 900];
  element.animate([{ opacity: 0 }, { opacity: 1 }], { duration, delay, fill: "backwards" });
}

// The outline and header change size while the name travels along
function move(shape: DrawnShape, origin: DrawnShape, seconds: number): void {
  const { kind, element, box, name } = shape;
  const options = { duration: seconds * 1000, easing: "cubic-bezier(.4,0,.2,1)" };
  const moved = JSON.stringify([box, name]) !== JSON.stringify([origin.box, origin.name]);
  if (!moved && kind === origin.kind) {
    return;
  }
  const outline = ({ x, y, width, height }: Outline) => ({
    x: `${x}px`,
    y: `${y}px`,
    width: `${width}px`,
    height: `${height}px`,
  });
  for (const child of element.children) {
    if (child.classList.contains("box")) {
      child.animate([outline(origin.box), outline(box)], options);
    } else if (child.classList.contains("header")) {
      const scale = origin.box.width / box.width;
      const start = `translate(${origin.box.x - box.x * scale}px, ${origin.box.y - box.y}px) scaleX(${scale})`;
      child.animate([{ transform: start }, { transform: "none" }], options);
    } else if (child.classList.contains("name")) {
      const start = `translate(${origin.name.x - name.x}px, ${origin.name.y - name.y}px)`;
      child.animate([{ transform: start }, { transform: "none" }], options);
    } else {
      appear(child, seconds);
    }
  }
}
