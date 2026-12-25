// Where each state of a focus drawing was in the previous one, so that it can
// move from there. States move the way the machine does: the next state's box
// grows into the card, while the card of the state that was left shrinks into
// a box. That box is the one on the left, or on the right when the machine
// returns to where it came from.

export type Kind = "card" | "source" | "target";

export type Shape = {
  kind: Kind;
  state: string;
  // The card that a neighbour belongs to
  of?: string;
};

export type Key = `${Kind} ${string}`;

export function keyOf({ kind, state }: Pick<Shape, "kind" | "state">): Key {
  return `${kind} ${state}`;
}

// The shape that each shape of `after` comes from; none for new ones
export function findOrigins(before: Shape[], after: Shape[]): Map<Shape, Key> {
  const old = new Set(before.map(keyOf));
  const cards = new Set(after.filter(({ kind }) => kind === "card").map(({ state }) => state));
  const wasLeft = (state: string) => old.has(keyOf({ kind: "card", state })) && !cards.has(state);
  const isReturn = (card = "") =>
    !old.has(keyOf({ kind: "card", state: card })) &&
    old.has(keyOf({ kind: "source", state: card }));

  const candidates = ({ kind, state, of }: Shape): Kind[] => {
    if (kind === "card") {
      return ["card", "source", "target"];
    }
    if (!wasLeft(state)) {
      return [kind];
    }
    // The card of the state that was left can only shrink into one box
    const hasTarget = after.some((s) => s.kind === "target" && s.state === state && s.of === of);
    const side: Kind = isReturn(of) && hasTarget ? "target" : "source";
    return kind === side ? ["card"] : [];
  };

  const origins = new Map<Shape, Key>();
  for (const shape of after) {
    const key = candidates(shape)
      .map((kind) => keyOf({ kind, state: shape.state }))
      .find((candidate) => old.has(candidate));
    if (key) {
      origins.set(shape, key);
    }
  }
  return origins;
}
