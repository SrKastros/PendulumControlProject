---
name: pendulum-parts-sourcing
description: Choose, price and verify parts for the pendulum from Amazon, AliExpress or distributors, and get real dimensions and 3D models for them. Use for the parts list, buying links, component STEP files, cheaper alternatives and checking delivered parts.
---

# Parts: buy the right one, model the real one

A wrong hole pattern costs a new print and a week of waiting. A listing is a claim by a seller, not a drawing.

## Find

1. Start from what the owner already has. Ask or read the parts list before adding anything.
2. Write the need first: function, load, voltage, current, size limits. Then search.
3. Prefer common standard parts: 608, 6702, 6705 or 6707 bearings, GT2 belts, M3 and M4 screws. Sellers disappear, standard sizes stay.
4. Give two sellers or a drop-in replacement for every part that others depend on.
5. Record price, currency, delivery to the owner's country, and the date. Add shipping and minimum pack sizes: the cheapest unit price is often not the cheapest order. Never invent a price or a link. If a page did not open, say so.

Do not save money on the mains supply, fuses, contactor, stop button or wire. Buy these from a distributor or maker with a data sheet and genuine approval marks. A CE sign on a listing proves nothing.

## Confirm dimensions

Look for each critical dimension in this order and record where it came from:

| Confidence | Source |
| --- | --- |
| high | maker's drawing, data sheet or STEP for the exact part number; a standard; a measurement of the delivered part |
| medium | drawing from a seller, or the maker's data for a part of the same standard size |
| low | listing text, a photo, or a guess |

- Compare two independent sources for anything that sets a hole, bore, shaft or height. Sellers copy each other, so two listings with the same picture are one source.
- When sources disagree, list both and design a slot or a small replaceable adapter that accepts either.
- A low value must never fix a part that is expensive or slow to remake.

## Real 3D models

Use, in order: the maker's STEP; a model by the maker of an equal standard part; an open model with a licence; your own model from the drawing. For each one:

1. Read the licence before adding it to the repository. Many download sites allow use but not copying: link those and keep a simple own model instead.
2. Open it and measure bounding box, hole spacing, bore and shaft against the data sheet. Many community models are wrong.
3. Check units and origin, and remove tiny internal details.
4. Record maker, part number, revision, link, licence, what was compared and what is still open. An own model from a listing is a stand-in: call it that.

## Clones and lookalikes to check

- ODrive 3.6 copies, also sold as XDrive 3.6; not the XDrive-S or Mini, which drive one motor: board version, 24 V or 56 V, firmware, brake resistor terminals.
- Motors "5010 360KV": length, shaft, hole circles and wire side differ between sellers.
- The owner lives in Spain: 230 V, Schuko plugs, prices in euros with VAT. Shops: amazon.es, es.aliexpress.com, filament2print, Leroy Merlin, RS.
- AS5048A boards: size, hole spacing and pad order differ. The owner's board is a disc of 17 mm with flat sides 14 mm apart. The printed pocket centres it by that edge, and the clip has a pin for each of its two holes, so outline, holes and the middle of the chip matter. Magnets must be magnetised across the diameter. Many cheap ones are not.
- Belts: closed length and tooth count, GT2 profile, glass or steel cord.
- Printed-part screws: heat-set insert outside diameter and length differ by brand. Set the hole from the bought insert.

## When parts arrive

Give the owner a one-page list: part, dimension, how to measure it, expected value, accepted range, and what to do if it fails. Measure before printing the parts that touch it. Put measured values and dates in `hardware/cad/params.py` and `hardware/parts.csv`, then generate and check again as `hardware/README.md` shows.

## Parts list

One row per part: number, function, exact name, quantity, seller and link, price and date, key dimensions with confidence, 3D model source, replacement, owned or to buy. The total must state what it leaves out.
