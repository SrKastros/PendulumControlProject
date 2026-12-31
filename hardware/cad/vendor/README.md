# Models made by others

Compressed STEP files used by `boards.py` for bought parts. They were converted and reduced (small parts of the boards left out); outlines
and holes are unchanged.

| File | Origin | Licence |
| --- | --- | --- |
| `stop_button_lay37.step.gz` | [FreeCAD parts library](https://github.com/FreeCAD/FreeCAD-library), `Electrical Parts/Electrical Switches/EmergencyButton-Disk_LAY37.step`, commit 398e284 | CC BY 3.0 |
| `raspberry_pi_sockets.step.gz` | the same library, `Computing/SingleBoardComputers/Raspberry/Raspberry Pi 4B`: only its LAN, USB, audio, camera, display and card sockets, moved to the places of a Pi 3 | CC BY 3.0 |
| `crystal_hc49.step.gz` | [KiCad packages3D](https://gitlab.com/kicad/libraries/kicad-packages3D), `Crystal_HC49-4H_Vertical` | CC BY-SA 4.0 with the KiCad exception |
| `hdmi_a.step.gz` | the same, `HDMI_A_Amphenol_10029449-x01xLF_Horizontal` | the same |
| `ntc_disc_20.step.gz` | the same, `RV_Disc_D21.5mm_W4.9mm_P10mm` | the same |
| `pin_header_2x20.step.gz` | the same, `PinHeader_2x20_P2.54mm_Vertical` | the same |
| `pin_socket_2x20.step.gz` | the same, `PinSocket_2x20_P2.54mm_Vertical` | the same |
| `soic18.step.gz` | the same, `SOIC-18W_7.5x11.6mm_P1.27mm` | the same |
| `soic8.step.gz` | the same, `SOIC-8_3.9x4.9mm_P1.27mm` | the same |
| `terminal_block_2.step.gz` | the same, `TerminalBlock_Phoenix_MKDS-1-2-3.81_1x02_P3.81mm_Horizontal` | the same |
| `usb_micro_b.step.gz` | the same, `USB_Micro-B_Molex_47346-0001` | the same |

KiCad's exception allows the use of its models in a design without passing its licence on to that design. The files themselves stay under
[CC BY-SA 4.0](https://creativecommons.org/licenses/by-sa/4.0/): keep this table when you copy them. Text of the exception:
[KiCad library licence](https://www.kicad.org/libraries/license/).

## What is not a maker's model

- **Motor drive, Makerbase XDrive 3.6:** outline and twelve holes from the [size drawing](https://makerbase3d.com/product/makerbase-xdrive3-6-56v-high-precision-brushless-servo-motor-controllerbased-on-odrive3-6-upgrade/)
  in the maker's shop. Terminals, sockets and capacitors are scaled from the photos on the same page, good to about 1 mm. The heights are
  estimates. Measure your board before you print the floor: [xdrive.md](../../../docs/xdrive.md).
- **Raspberry Pi 3 Model B:** outline, holes and heights of the sockets from the
  [maker's drawing](https://datasheets.raspberrypi.com/rpi3/raspberry-pi-3-b-mechanical-drawing.pdf); positions of the sockets along the edges
  compared with [NopSCADlib](https://github.com/nophead/NopSCADlib), `vitamins/pcbs.scad`.
- **Supply, relay, brake resistor, cut-out, converter, fuse holder, DC socket and CAN board:** no maker's file was found. Drawn from the
  dimensions in the [parts list](../../parts.csv), which also says how sure each one is.
