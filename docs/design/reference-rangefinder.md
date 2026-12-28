# Reference rangefinder: an ultrasonic cone (design)

The reference implementation of the rangefinder interface. It implements the
[rangefinder specification](../spec/rangefinder.md) and the common rules (`RIS-COM-*`) in full; it adds no key and no
new behaviour.

## 1. Where the calculation comes from

It is the ultrasonic sensor of [hakoniwa-mujoco-robots](https://github.com/hakoniwalab/hakoniwa-mujoco-robots)
(`src/sensors/ultrasonic/`, MIT, commit `ffde687`), moved behind the interface: rays on a grid inside the cone, each hit
projected on the forward axis, the nearest one wins, then noise per distance band, rounding and clamping. The rays now
go through the host's `IRayCaster`, so the calculation knows no physics engine.

## 2. What differs, and why

| | Original | Here | Reason |
|---|---|---|---|
| Nothing hit | the maximum | +inf, or the maximum with `no_return: "limit"` | RIS-COM-120. "Nothing there" and "a wall at the maximum" are different answers |
| Nearer than the minimum | the minimum; the status depends on the order of the rays | -inf, or the minimum with `"limit"` | RIS-COM-120, RIS-RNG-040: the nearest hit decides, in any order |
| Hit exactly at the maximum | nothing hit | a hit | RIS-COM-120: only farther than the maximum is out of range |
| Noise when nothing is hit | added to the maximum if a band covers it | none | RIS-COM-140 |
| Rounding | per band, and only when that band has noise | one `range.resolution`, always | RIS-COM-150. A sensor's resolution does not go away with its noise |
| Variance | from the band of the noisy value | from the band of the true range | RIS-RNG-060 |
| Noise given in percent | not read from the file | `percent` | RIS-COM-130 |
| Seed | one fixed seed, the same for every sensor; reset does not restart it | from the host's seed and the sensor's name; reset restarts it | RIS-COM-090 to -110 |

With no noise and no rounding, and a hit inside the range, the two give the same value. Checked with both programs in
one MuJoCo scene, 20,000 random sensor poses per row, both with the ray function of the engine. The original's maximum
or minimum in place of our +inf or -inf counts as the same answer:

| Cone | Hits | Bit-identical | Largest difference [m] | Nothing hit | Nearer than the minimum | Different answers |
|---|---|---|---|---|---|---|
| 1 ray | 9169 | 3130 | 8.9e-16 | 10808 | 23 | 0 |
| 9 rays, 70 deg | 19593 | 8787 | 8.9e-16 | 0 | 407 | 0 |
| 7 rays, 30 deg horizontal, 0 vertical | 9865 | 3188 | 8.9e-16 | 10103 | 32 | 0 |
| 25 rays, 90 deg | 18982 | 6478 | 3.3e-16 | 0 | 1018 | 0 |
| 9 rays, minimum 0.4 m | 5802 | 2446 | 8.9e-16 | 0 | 14198 | 0 |

The remaining differences are rounding of the last digit: the original turns the rays into the world frame and projects
there, and here the projection is in the sensor frame.

## 3. The reference implementation may now add errors

Until now it returned true values only. A rangefinder without its accuracy and resolution would drop part of the
calculation that is moved here. So it follows one rule: **an error appears only when the definition asks for it.**
Without `accuracy` and `range.resolution` it returns the true projected range.

## 4. Random numbers

The seed is the 32-bit FNV-1a hash of `<seed>/<vehicle name>/<vehicle index>/<sensor name>/accuracy`, in decimal where
it is a number. It starts a `std::mt19937`. One Gaussian value takes two draws, `u = (draw + 0.5) / 2^32` each, and is
`sqrt(-2 ln u1) cos(2 pi u2)` (Box-Muller), written out here because
`std::normal_distribution` differs between C++ libraries. Without a host seed, `std::random_device` gives one.

## 5. Limits

The cone is a pyramid of single rays: an object between two rays is not seen, and a surface is seen at any angle. A real
echo spreads, and is lost on a slanted or soft surface. The specification leaves these out, and so does this.
Each full angle is below pi, so that every ray points forward (RIS-RNG-050 divides by its forward part).
