---
name: pendulum-build-guide
description: Write or check the step-by-step guide to print, assemble, wire and first test the pendulum. Use for the build section of the repository, the assembly manual, step pictures or animations and the printing guide.
---

# Step-by-step build guide

The reader has hand tools, a printer and a multimeter, and has never seen the design. They build alone and in order. Each step must work with only what came before it. The guide is `docs/build.md`, with a Spanish version in `docs/es/construir.md`: change both.

## Order

1. Tools, parts and prices. Say what is owned.
2. Measure the delivered parts, before printing.
3. Print a test piece: bearing seat, insert, screw hole and shaft fit, in several sizes. Put the best size in the parameters.
4. Print: orientation, walls, infill, supports, time and mass per part.
5. Prepare: inserts, tubes, magnets.
6. Assemble small groups, each with its own check.
7. Join the groups. Belts, tension and free turning by hand.
8. Wire with the supply unplugged. Check, then power without motors.
9. First motion. Link to `docs/bring-up.md` and `docs/safety.md`, do not write a second version.

## One step

- A title that says the result, one action, and one picture from the side where the builder looks.
- Parts and screws for this step only, with numbers from the parts list: "4 x M3 x 10".
- What to see when it is right, with a number where possible: "turns freely", "gap 1.1 mm".
- The likely mistake, if there is one, and how to undo it.
- A warning goes before the action, never after.

Stop the builder where going on would damage something: magnet polarity and gap, bearing seat, belt path, supply polarity, resistance between plus and minus, the board under the rails and the stop button.

## Check before publishing

Use the 3D model for these. Reading the text is not enough:

1. Every part can reach its place in a straight or stated path, with the parts already mounted. This found four impossible orders in an earlier revision.
2. Every screw has room for its driver, 8 mm wide and 55 mm long, and enough thread. It does not reach the bottom of the hole.
3. The screws and parts used in all steps add up to the parts list, with nothing left over.
4. Both links turn a full circle by hand without touching belts, wires, screws or the board.
5. Wires in the text match the wiring table and the pin names in the code.
6. Every link, picture and file in the guide exists.

## Words

Write that nothing has been built, until someone has built it. Do not call the stop circuit certified. Mains wiring is for a qualified person, or a closed supply is used. No motor turns without a yes from the person beside the robot.

When a builder reports a problem, correct the design or the step, not only the answer.
