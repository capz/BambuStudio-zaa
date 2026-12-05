# Fins supports

Enable supports in **Process → Support** and select **fins(auto)** under **Type**. Fins are thin walls with widened feet. Where a wall can reach a nearby edge, a short horizontal tine touches the part on a single print layer. The clearance around the wall makes the support easier to break away.

Fins are placed automatically. They use the **Support/raft base** filament selected for the object, including its process default. The existing overhang threshold, painted enforcers and blockers guide placement. Inspect the result in **Preview** before printing.

Fins need room to stand on the build plate and reach the overhang. A raft, obstructed footing, narrow opening or a nearby object can prevent placement. If Bambu Studio cannot cover all required overhangs for an object, it discards that object's fins and asks you to select another support type. Choose Normal or Tree and slice again.

## Credit

The design is based on [Support Fins](https://github.com/gittrahan/support-fins) by **Matthew Trahan** ([gittrahan](https://github.com/gittrahan)), released under the [MIT License](https://github.com/gittrahan/support-fins/blob/a47cf47b5b0dc42a50ea3e42771c16636ca6b168/LICENSE). The Bambu Studio generator uses Trahan's [fin geometry specification](https://github.com/gittrahan/support-fins/blob/a47cf47b5b0dc42a50ea3e42771c16636ca6b168/docs/FIN-SPEC.md) as its reference for the foot, clearance and single-layer tines. The specification credits Slant3D for the underlying breakaway fin technique.
