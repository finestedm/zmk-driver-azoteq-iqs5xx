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
- Vertical scroll.
- Horizontal scroll.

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
        two-finger-tap;

        scroll;
        natural-scroll-y;
        natural-scroll-x;

        bottom-beta = <5>;
        stationary-threshold = <5>;

        switch-xy;
    };
};
```

## Runtime diagnostics

Temporary hardware diagnostics can be enabled with:

```conf
CONFIG_INPUT_AZOTEQ_IQS5XX_DIAGNOSTICS=y
CONFIG_INPUT_AZOTEQ_IQS5XX_DIAGNOSTIC_INTERVAL_MS=1000
CONFIG_INPUT_LOG_LEVEL_INF=y
```

Use ZMK's `zmk-usb-logging` build snippet to collect the output over USB. The
driver keeps the normal 9-byte event read unchanged and samples finger 1's
absolute position at most four times per second while a touch is active.

The periodic `diag` lines report:

- RDY interrupt, work-handler, coalesced-work, and submit-error counters.
- Successful, failed, and consecutive I2C event reads, including the last
  error code and recovery messages.
- Finger count, relative movement, sampled absolute position, touch strength,
  touch area, and the observed coordinate range.
- Controller reset, Re-ATI, ATI error, missed-report, too-many-fingers, and
  palm-detection counters.

Diagnostics increase power consumption and logging changes timing slightly,
so disable them after the fault has been captured.

