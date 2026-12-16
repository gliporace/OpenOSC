# Wow and flutter meter

<img src="../.github/images/wow-flutter.png" width="640" alt="Wow and flutter meter on a ZT703S reading a 3150 Hz test tape: 0.202 % DIN weighted 2-sigma peak, 0.107 % RMS">

The wow and flutter meter measures the speed variation of a tape deck or record player from a 3000 Hz or 3150 Hz test tone on CH1. It shows the peak on an analog needle meter, the frequency, drift, RMS and level beside it, and a 3.2 s trend of the deviation. It is a live meter: it does not log or export readings and shows no flutter spectrum.

> [!WARNING]
> OpenOSC is in active development. The meter has been tested on a ZT703S only. The ZT706S build has not been run on hardware.

## Open the meter

1. Connect the test tone to **CH1**. Play a test tape or record, or use the generator to check the meter (see [Accuracy](#accuracy)).
2. In **Oscilloscope** mode, press **RUN** if the capture is stopped.
3. Open **ANALYZE**: press **F4**. If the cursor lines are on, F4 selects the cursors instead, so press **F4** and then **MENU**.
4. Select **Wow & flutter**, the last row, and press **MENU**.

The meter sets CH1 up for itself: AC coupling, an edge trigger and its own V/div. Your scope settings are put back when you exit.

## Keys

| Key | Action |
| --- | --- |
| **F1** | Tone: 3150 Hz or 3000 Hz |
| **F2** | Weighting: DIN weighted or unweighted |
| **F3** | Peak: 2σ or Max (see [Readings](#readings)) |
| **Up**, **Down** | Meter range (full scale): 0.1 %, 0.4 %, 1 % or 4 % |
| **Left**, **Right** | CH1's V/div by hand: Left for more gain, Right for less |
| **MENU** | Measure the tone again and choose CH1's V/div automatically |
| **F4** or **MODE** | Exit and restore the scope |
| Long **HOLD** | Screenshot |

The tone, weighting, peak and range stay selected until power-off.

## Readings

| Reading | Meaning |
| --- | --- |
| **Peak 2σ** | The deviation exceeded only 5 % of the time over the last 2 s, in large digits and on the needle. This is the default. |
| **Peak Max** | The largest deviation in the last 2 s, in large digits and on the needle |
| **RMS** | The root mean square deviation over the last 2 s |
| **Frequency** | The tone's mean frequency |
| **Drift** | The tone's offset from 3000 Hz or 3150 Hz, a constant speed error |
| **Level** | The tone's peak-to-peak voltage at CH1 |

- **DIN weighted** follows IEC 60386 / DIN 45507 / AES6: 0 dB at 4 Hz, within 1 dB of the standard's table from 0.1 Hz to 200 Hz.
- **Unweighted** is a 0.5 Hz to 200 Hz band-pass.
- **Peak 2σ** is how software meters such as wfgui quote the peak, and it is close to the DIN peak on a deck's spec sheet. For random flutter it is about 2 × RMS. For a steady sinusoidal speed variation it reads that variation's peak, as IEC's quasi-peak detector does.
- **Peak Max** reads random flutter about 1.5 times higher than Peak 2σ. Use it to catch short bursts.
- IEC's quasi-peak detector itself is not modelled, so short bursts may read differently from a dedicated meter.

After the tone is found, the meter shows **Settling...** for about 4 s before the first readings. If the status line says **No 3150 Hz tone on CH1**, the meter is not locked to a tone within 10 % of the selected frequency.

## How it works

The meter times every rising and falling edge of CH1's trigger comparator with a hardware timer. Each sample is one full period of the tone, measured between two edges of the same direction.

To keep the comparator's noise low, the meter works in two steps:

1. **Measure:** it changes CH1's V/div until the tone fits on the screen without clipping, and measures the tone. That measurement becomes **Level**.
2. **Overdrive:** it switches CH1 to the most sensitive range that keeps the tone within 125 divisions. That is usually 20 mV/div. The trace is clipped, but the comparator still sees every crossing, and the steeper crossing makes its timing noise smaller.

The meter also moves the trigger level until the comparator's output is high for half of each cycle. This puts the threshold at the middle of the tone, where the sine is steepest.

If the tone is gone for 10 s, the meter measures it again. Press **MENU** to measure again straight away, for example after changing the playback level.

The line at the bottom of the trend box is for diagnostics:

- **Before a reading:** edges per second, chatter per second (c), meter restarts per second (r), dropped edges (d) and the duty cycle, for example `CH1 6300/s c 0/s r 0/s d 0  duty 50%`. A locked 3150 Hz tone gives about 6300 edges per second.
- **With a reading:** CH1's V/div, how it was chosen (measuring, auto or manual) and the duty cycle.

## Accuracy

On a ZT703S, with the built-in generator's 3150 Hz sine connected to CH1, the meter reads:

| Generator setting | Level | DIN peak |
| --- | --- | --- |
| High (2.5 V) | 2.45 Vpp | about 0.004 % |
| Low (1.0 V) | 1.02 Vpp | about 0.010 % |

These readings include the generator's own flutter. A larger tone gives lower readings, so play test tones at a good level. Readings of a few thousandths of a percent are near the meter's limit.
