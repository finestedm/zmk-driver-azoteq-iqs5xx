# ZMK driver for Azoteq IQS5XX trackpads

## Compatibility

This driver should work with any IQS5XX based trackpad. However, it has only been tested and known to work with the following models:

- TPS43 (Reached EOL)
- TPS65 (Reached EOL) per @Mac10goesBRRRT

Feel free to send a pull request if you test with any of the following models:

- TPR40
- TPR48
- TPR54
- TPE60
- TPE48
- TPS48

## Supported features

- Trackpad movement.
- Single finger tap: Reported as a left click.
- Two finger tap: Reported as a right click.
- Press and hold: Reported as a continuos left click (allows click and drag).
- Tap-drag: a tap followed by a second touch holds the left button for dragging.
- Vertical scroll.
- Horizontal scroll.
- Driver-recognized four-direction three-finger swipe.
- Optional automatic two-stage low-power mode with touch wake-up.
- Optional adaptive low-speed pointer gain for smoother precise movement.
- Optional edge continuation during press-and-hold or tap-drag.

## Usage

- Specify a node with the "azoteq,iqs5xx" compatible inside an i2c node in your keyboard overlay.
- Reference it from an input listener:

```
/ {
    tps43_input: tps43_input {
        compatible = "zmk,input-listener";
        device = <&tps43>;
    };
};

&arduino_i2c {
    status = "okay";
    tps43: iqs5xx@74 {
        status = "okay";
        compatible = "azoteq,iqs5xx";
        reg = <0x74>;

        reset-gpios = <&arduino_header 14 GPIO_ACTIVE_LOW>;
        rdy-gpios = <&arduino_header 15 GPIO_ACTIVE_HIGH>;

        /*
         * Potentially non-exhaustive list of configuration options.
         * See: dts/bindings/input/azoteq,iqs5xx-common.yaml for a full list.
         */
        one-finger-tap;
        press-and-hold;
        press-and-hold-time = <250>;
        tap-drag;
        tap-drag-timeout-ms = <300>;
        two-finger-tap;
        three-finger-swipe;
        three-finger-swipe-invert-y;
        three-finger-swipe-threshold-percent = <18>;

        scroll;
        natural-scroll-y;
        natural-scroll-x;

        bottom-beta = <5>;
        stationary-threshold = <5>;

        /* Smooth and amplify only small deltas; fast swipes stay unchanged. */
        low-speed-gain-percent = <220>;
        low-speed-threshold = <6>;

        /* After 30s idle use LP1; after 180s in LP1 use deeper LP2. */
        low-power;
        low-power-idle-timeout-s = <30>;
        low-power-lp1-timeout-s = <180>;
        low-power-lp1-report-rate-ms = <80>;
        low-power-lp2-report-rate-ms = <320>;

        /* Continue a held drag when the finger reaches an edge. */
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

Low-power mode uses the IQS5xx automatic sensing state machine. LP1 and LP2
keep the regular trackpad channels active at progressively slower scan rates,
so the entire surface can wake the controller. The driver deliberately does
not use the lower-current ALP channel because its electrode selection,
sensitivity, and ATI setup are hardware-specific. It also does not use the
controller's suspend state, which would require a separate wake signal.

Edge motion is gated by a driver-owned `press-and-hold` or `tap-drag` and one
active contact. Entering another gesture, lifting the finger, leaving the edge
zone, or releasing the drag cancels synthetic movement immediately. Speed
ramps from `edge-motion-min-step` to `edge-motion-max-step` so selecting text
near an edge starts controllably but can continue across a larger document.

Adaptive low-speed gain scales only small relative deltas and preserves the
fractional remainder between reports. This avoids quantization gaps during
precise motion while leaving fast movement at its original 1x gain.

The IQS5xx gesture engine does not provide a native three-finger swipe. When
`three-finger-swipe` is enabled, the driver reads the first three absolute
positions and follows their centroid. It emits `INPUT_BTN_3` for a swipe left
and `INPUT_BTN_4` for a swipe right, `INPUT_BTN_5` for up, and `INPUT_BTN_6`
for down, once per contact session. If a downstream input processor inverts
normal movement, also set `three-finger-swipe-invert-x` and/or
`three-finger-swipe-invert-y` for the affected axes.

Map the four private events to operating-system shortcuts on the central ZMK
input listener. This Windows example switches virtual desktops horizontally,
opens Task View on swipe up, and shows the desktop on swipe down:

```dts
#include <behaviors.dtsi>
#include <dt-bindings/zmk/keys.h>
#include <zephyr/dt-bindings/input/input-event-codes.h>

/ {
    input_processors {
        desktop_swipe: desktop_swipe {
            compatible = "zmk,input-processor-behaviors";
            #input-processor-cells = <0>;
            codes = <INPUT_BTN_3 INPUT_BTN_4 INPUT_BTN_5 INPUT_BTN_6>;
            bindings = <
                &kp LC(LG(RIGHT))
                &kp LC(LG(LEFT))
                &kp LG(TAB)
                &kp LG(D)
            >;
        };
    };
};

&trackpad_listener {
    input-processors = <&desktop_swipe>;
};
```

For GNOME, replace the bindings with `&kp LG(PG_DN)` and `&kp LG(PG_UP)`.

