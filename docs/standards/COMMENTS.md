# Comments

A comment in code or config (C++, Python, CMake, launch, YAML) says what the code cannot. The
reasoning, evidence and history behind a change go in its commit message, its PR or a `.md` under
`docs/`; git keeps the old design.

- Say why: the constraint, the invariant, the trap. Never restate the signature or the next line.
- Most blocks are 1–4 lines. A longer one needs a formula, a protocol or a subtle invariant.
- No history ("previously", "this replaced") and no build-up: state the point once, one idea per
  block.
- A `///` block on a header declaration says what the thing is and what a caller could get wrong,
  not how it works inside. A framework override needs none. A field gets one trailing line: its
  unit, frame or rule.
- An inline `//` explains a line that looks wrong but is right; plainly readable code gets none.
- Keep units and frames (`// N*m/rad`), ADR citations, links, formulas, copyright headers, lint and
  formatter directives (`// NOLINT`, `# noqa`, `*INDENT-OFF*`), and any warning that prevents a bug,
  such as a load-bearing declaration order.
- Write plain, complete sentences: short is not cryptic, and "the fix" or a bare issue number
  tells a reader nothing.
- Apply this to the comments you write or edit, and trim an old comment when you change the code
  it describes.

```cpp
// Too much: restates the code, then narrates the bug it replaced.
// Non-RT subscription. The callback runs on the executor thread and publishes to the SPSC buffer.
// It used to read joint_names_ while on_cleanup() cleared them, which raced, so now ...
// Enough: what a reader would get wrong.
// The callback holds its own input: one still running after cleanup must not read the controller.
```
