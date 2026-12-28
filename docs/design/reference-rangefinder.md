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

With no noise and no rounding, and a hit inside the range, the two give the same value.

## 3. The reference implementation may now add errors

Until now it returned true values only. A rangefinder without its accuracy and resolution would drop part of the
calculation that is moved here. So it follows one rule: **an error appears only when the definition asks for it.**
Without `accuracy` and `range.resolution` it returns the true projected range.

## 4. Random numbers

The seed is the 32-bit FNV-1a hash of `<seed>/<vehicle name>/<vehicle index>/<sensor name>/accuracy`, in decimal where
it is a number. It starts a `std::mt19937`. One Gaussian value takes two draws (Box-Muller), written out here because
`std::normal_distribution` differs between C++ libraries. Without a host seed, `std::random_device` gives one.

## 5. Limits

The cone is a pyramid of single rays: an object between two rays is not seen, and a surface is seen at any angle. A real
echo spreads, and is lost on a slanted or soft surface. The specification leaves these out, and so does this.
Each full angle is below pi, so that every ray points forward (RIS-RNG-050 divides by its forward part).
