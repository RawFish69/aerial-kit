# Aerial Kit branding

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="../apps/configurator/public/brand/aerial-kit-logo-dark.svg">
  <img src="../apps/configurator/public/brand/aerial-kit-logo.svg" alt="Aerial Kit logo" width="480">
</picture>

The name is **Aerial Kit**, with a space. The symbol is a rocket-style drone leaning into flight: a pointed body with swept wings at the tail, four rotors and an engine. The nose, body, engine and rotors are separate parts, like a kit. The rocket leans 34°, the same angle as the diagonals in the lettering. That makes its left wing level, at the height of the bar in the A.

| File | Use |
| --- | --- |
| [aerial-kit-logo.svg](../apps/configurator/public/brand/aerial-kit-logo.svg) | Symbol and name, on light backgrounds |
| [aerial-kit-logo-dark.svg](../apps/configurator/public/brand/aerial-kit-logo-dark.svg) | Symbol and name, on dark backgrounds |
| [aerial-kit-mark.svg](../apps/configurator/public/brand/aerial-kit-mark.svg), [aerial-kit-mark-dark.svg](../apps/configurator/public/brand/aerial-kit-mark-dark.svg) | Symbol alone |
| [aerial-kit-icon.svg](../apps/configurator/public/brand/aerial-kit-icon.svg) | App icon, any background, 24 px and up |
| [aerial-kit-icon-small.svg](../apps/configurator/public/brand/aerial-kit-icon-small.svg) | App icon up to 20 px, and the favicon. Solid rotors, no engine |

| Colour | On light | On dark |
| --- | --- | --- |
| Nose, body and lettering | `#0a1f44` navy | `#ffffff` |
| Rotors, engine and the K | `#0098e0` cyan | `#2cc4ff` |
| Icon tile | `#10316e`, white rocket, `#2cc4ff` rotors and engine | the same |

Keep the shapes, proportions and lean as they are, and leave clear space of at least one rotor's width around the logo. In one colour, fill every part with that colour.

Use **AK Firmware** for the flight-controller component in `firmware/`, **AK ESC** for the ESC core in `firmware/esc/`, **AerialKit 2.4GHz LoRa Transceiver** for the radio hardware/firmware, and **web configurator** for the browser app in `apps/configurator/`. Existing board names, protocol identifiers and Python import paths retain their technical names.
