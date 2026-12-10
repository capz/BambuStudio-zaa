# Fins supports

Enable supports in **Process → Support** and select **fins(auto)** under **Type**. Fins are thin walls with widened feet. Where a wall can reach a nearby edge, a short horizontal tine touches the part on a single print layer. The clearance around the wall makes the support easier to break away.

Fins are placed automatically. Fin bodies use the object's **Support/raft base** filament. Tines use the configured **Support/raft interface** filament and fall back to the base filament when the interface is set to **Default**. The existing overhang threshold, painted enforcers and blockers guide placement. Inspect the result in **Preview** before printing.

Fins need room to stand on the build plate and reach the overhang while maintaining **Top Z distance**. With **Remove small overhangs** enabled, an automatically detected lip can be skipped if a fin cannot fit and the model's previous extrusion layer already supports the lip.

When **On build plate only** and **Remove small overhangs** are both enabled, Studio can extend a wall into open space beside a narrow contact. It finds reachable contacts using the clearance of the foot, wall and tip. Areas blocked by the model's projection and remnants smaller than one bead are omitted from this layout. Painted enforcers and layers set to force support still require coverage.

A raft, obstructed footing, narrow opening or a nearby object can prevent placement. If Bambu Studio cannot cover all required overhangs for an object, it discards that object's fins and asks you to select another support type. Choose Normal or Tree and slice again.

## Sway braces

In Advanced mode, enable **Sway braces** under **Process → Support** while using **fins(auto)**. Studio places tapered, plate-seated ribs beside suitable upright faces of tall parts, including parts that have no overhangs. The ribs use the object's **Support/raft base** filament and grip the part with single-layer tines. These tines follow the same interface filament setting as overhang tines.

| Setting | Default | Effect |
| --- | ---: | --- |
| Brace grip from | 0 mm | Height above the plate where tines can start gripping. At zero, the first contact can start above the brace foot. |
| Brace tine spacing | 6 mm | Vertical distance between tines. Shorter spacing adds more contact points and can leave more marks. |
| Brace depth | 15% | Depth at the bed as a share of rib height. The rib tapers upward and has a 60 mm depth cap before the foot flange. |

Sway braces start off. Studio skips candidate ribs that cannot get a clear seat and enough contacts. Inspect the toolpaths in **Preview** after slicing.

Sway braces require the **By layer** print sequence. With **By object** selected, slicing asks you to disable Sway braces or switch to **By layer**, because sequential printhead clearance does not include the brace geometry.

## Credit

The design is based on [Support Fins](https://github.com/gittrahan/support-fins) by **Matthew Trahan** ([gittrahan](https://github.com/gittrahan)), released under the [MIT License](https://github.com/gittrahan/support-fins/blob/a47cf47b5b0dc42a50ea3e42771c16636ca6b168/LICENSE). The Bambu Studio generator uses Trahan's [fin geometry specification](https://github.com/gittrahan/support-fins/blob/a47cf47b5b0dc42a50ea3e42771c16636ca6b168/docs/FIN-SPEC.md) as its reference for the foot, clearance and single-layer tines. The specification credits Slant3D for the underlying breakaway fin technique.

Sway brace placement, taper and grip rules are based on Trahan's [Sway braces design](https://github.com/gittrahan/support-fins/blob/a47cf47b5b0dc42a50ea3e42771c16636ca6b168/docs/FIN-SPEC.md#sway-braces-tall-parts--webswayjs).
