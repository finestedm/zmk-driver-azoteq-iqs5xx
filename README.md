# ZMK driver for Azoteq IQS5xx trackpads

A reusable ZMK input driver for Azoteq IQS5xx trackpads, including the TPS43.
It is based on the original driver by Mariano Uvalle (AYM1607) and the work by
AllieCat, with deterministic no-RST startup, tap-drag, and drag-only edge
motion added here.

## Compatibility

The driver should work with IQS5xx-based trackpads. Known hardware from the
upstream projects includes:

- TPS43 (end of life)
- TPS65 (end of life)

Other IQS5xx modules may work but have not yet been verified in this fork.

## Features

- Relative pointer movement
- One-finger tap for left click
- Two-finger tap for right click
- Press-and-hold drag
- Double-tap followed by drag
- Vertical and horizontal scrolling
- Drag-only cursor continuation at the trackpad edge
- Optional physical reset, or software reset when no RST pin is wired
- Automatic active-mode and low-power Re-ATI by default
- Preservation of factory/NVD filter tuning by default
- Optional adaptive gain for small pointer movements
- Driver-recognized three-finger horizontal swipe

## Add the module to ZMK

Add this project to the `projects` section of the keyboard's `config/west.yml`.
Pin a tested commit SHA for reproducible builds.

```yaml
manifest:
  remotes:
    - name: finestedm
      url-base: https://github.com/finestedm
  projects:
    - name: zmk-driver-azoteq-iqs5xx
      remote: finestedm
      revision: <tested-commit-sha>
      path: modules/zmk-driver-azoteq-iqs5xx
```

## Devicetree example

Define the trackpad inside an I2C controller and reference it from a ZMK input
listener. The reset GPIO is optional; when it is omitted, the driver attempts
a software reset during initialization.

```dts
/ {
    tps43_input: tps43_input {
        compatible = "zmk,input-listener";
        device = <&tps43>;
    };
};

&arduino_i2c {
    status = "okay";

    tps43: iqs5xx@74 {
        compatible = "azoteq,iqs5xx";
        reg = <0x74>;
        status = "okay";

        rdy-gpios = <&arduino_header 15 GPIO_ACTIVE_HIGH>;
        /* Optional: reset-gpios = <&arduino_header 14 GPIO_ACTIVE_LOW>; */

        one-finger-tap;
        two-finger-tap;
        press-and-hold;
        press-and-hold-time = <250>;
        tap-drag;
        tap-drag-timeout-ms = <300>;

        scroll;
        natural-scroll-x;
        natural-scroll-y;

        /* 2.2x at delta 1, tapering to 1x at delta 6. */
        low-speed-gain-percent = <220>;
        low-speed-threshold = <6>;

        three-finger-swipe;
        three-finger-swipe-threshold-percent = <18>;

        edge-motion;
        edge-motion-margin-percent = <6>;
        edge-motion-delay-ms = <120>;
        edge-motion-interval-ms = <16>;
        edge-motion-ramp-ms = <800>;
        edge-motion-min-step = <1>;
        edge-motion-max-step = <8>;

        switch-xy;
    };
};
```

Edge motion only runs while the driver owns a left-button drag created by
tap-drag or press-and-hold. Reaching an edge during ordinary pointer movement
does not continue the cursor.

## Startup and tuning

When `reset-gpios` is absent, the driver waits for an open communication window
and sends the IQS5xx software-reset command. If that is not possible, it falls
back to the current sensor state so the input device can still start. Use
`skip-software-reset` only for hardware that requires this fallback.

Active-mode and low-power Re-ATI are enabled by default. They allow the sensor
to correct a poor startup calibration, which can otherwise make only part of
the surface respond temporarily. Set `disable-reati` only when debugging.

The module's factory/NVD filter settings are preserved by default. To replace
them explicitly, set `override-filter-settings` and then configure
`bottom-beta` and `stationary-threshold`.

`low-speed-gain-percent` can compensate for an operating system acceleration
curve that makes small TPS43 deltas feel disproportionately slow. The gain
tapers to `1x` at `low-speed-threshold`, so fast movement is left unchanged.

The TPS43/IQS5xx can report up to five simultaneous finger positions, but its
on-chip gesture engine only recognizes one- and two-finger gestures. When
`three-finger-swipe` is enabled, this driver reads the first three absolute
positions and recognizes a horizontal swipe from their centroid. It emits
`INPUT_BTN_3` for a swipe left and `INPUT_BTN_4` for a swipe right, once per
three-finger contact session. Use ZMK's `zmk,input-processor-behaviors` on the
central input listener to map those events to OS shortcuts.

If normal X movement is inverted later in the input pipeline, set
`three-finger-swipe-invert-x` so the gesture direction follows the cursor.

For example, the central side can map the two gesture events to Windows
virtual-desktop shortcuts:

```dts
#include <behaviors.dtsi>
#include <dt-bindings/zmk/keys.h>
#include <zephyr/dt-bindings/input/input-event-codes.h>

/ {
    input_processors {
        desktop_swipe: desktop_swipe {
            compatible = "zmk,input-processor-behaviors";
            #input-processor-cells = <0>;
            codes = <INPUT_BTN_3 INPUT_BTN_4>;
            bindings = <&kp LC(LG(RIGHT)) &kp LC(LG(LEFT))>;
        };
    };
};

&trackpad_listener {
    input-processors = <&desktop_swipe>;
};
```

For GNOME, replace the bindings with `&kp LG(PG_DN)` and `&kp LG(PG_UP)`.

Every available property is documented in
`dts/bindings/input/azoteq,iqs5xx-common.yaml`.

## License and attribution

MIT. Copyright and license notices from the upstream driver are retained.
