# Research prototype: a lidar-model predictor for organized clouds ("spin model")

Not a release format. A switch that is off by default; with the switch off the encoder output is unchanged.

## Idea
In an organized cloud of a spinning lidar (height H > 1, width W, point i has row r = i / W and column c = i % W),
every point lies close to

    p(r, c) = Rz(A_c) * (O_r + d * D_r)

a column azimuth A_c per column, and a line (origin O_r, direction D_r) per row in the frame rotated by -A_c.
So a point has one free number, d (its distance along the line of its row), not three. The chunk stores d as one
residual stream, plus three small corrections e = q - prediction(d), which are 0 for about 88% of the values and
+-1 for the rest at 1 mm. q is the quantized coordinate exactly as V6 computes it today, so the decoded cloud is
byte-identical to what standard V6 decodes.

Measured with a numpy emulation (`exp2.py`, `geom_model.py` next to this file; varint + ZSTD-1 as Cloudini does), geometry bytes
of frame 0, standard V6 -> spin model, parameters included:

    Ouster OS0-128  288246 -> 122204     OS1-128  297000 -> 124903     OS2-128  360346 -> 188276
    Ouster OS0-32    49745 ->  34240     OS1-32    85909 ->  48506     OS2-32    97159 ->  53920
    Ouster OS1-64    37361 ->  28241

## Integer prediction (decoder and encoder run exactly this; all values int64, `>>` is an arithmetic shift)
The exact rules are in the comment at the top of `cloudini_lib/src/v6_codec.cpp` ("The prediction of the spin model"), the
limits of the numbers in `v6_spin_model.hpp`; the tests `SpinPredictionIsFrozen` and `SpinModelMessagesAreFrozen` pin both.
Parameters: `O[r][3]` in units of resolution * 2^-12; `D[r][3]` scaled by 2^(30 - S), S from 0 to 8; cos and sin of A_c
scaled by 2^24. The products keep F fractional bits, 8 to 12, as many as the reach of the cloud allows. The decoder
checks the parameters when it reads them, and every d: a corrupt payload gives an exception.

## Fit (encoder only; `spin_fit()` in exp2.py is the reference)
1. Valid points only (the V6 validity mask), and for the azimuths only points farther than 1 m from the z axis.
2. A_c = circular mean over the rows of atan2(y, x) minus a row offset; the row offset = circular mean over the columns
   of atan2(y, x) - A_c; three rounds, starting with offsets 0.
3. Four rounds of: rotate every point by -A_c; per row fit a 3D line through its points (direction = main axis of the
   row's points, pointing away from the origin; O_r = the point of the line nearest to the origin); d = the rounded
   projection; then A_c again = weighted circular mean of the angle between the points and the model.
4. Convert to the integers above. The encoder then computes d with the integer parameters:
   d = round(((Rz(-A_c) q) - Oi / 4096) . Df / (Df . Df)) with Df = Di / 2^30, in double. Any d is valid for the
   format; a better d only makes e smaller.
A row with fewer than 8 valid points gets D = (1, 0, 0), O = 0.
The fit is a property of the sensor, so the encoder keeps it in `V6EncoderState` and fits again only when the encoder
probes again (every 16 clouds) or when the cloud size changes.

## Section layout (geometry mode 2, next to 0 = raw and 1 = predicted)
    mode = 2 (u8), predictor (u8, for the d stream), K (uvarint), mask_kind (u8), valid bitmap as today
    flags (u8): bit 0, the parameters follow: in the first chunk that uses the model, not in the others (the decoder keeps the parameters of the cloud,
        and rejects a second model). A few bytes can describe any number of columns, so the decoder reads the parameters
        only when the output buffer has room for the rest of the cloud.
    with bit 0: W (uvarint), H (uvarint), fraction, scale, origin shift, direction shift, kind of the azimuths (u8
        each), then zig-zag varints: the azimuths, then Oi (H x 3) and Di (H x 3), without the zero bits of their shift,
        then the frame and the motion, if any (see below).
        Azimuths, kind 0: ci[0..W) as second differences, then si[0..W). Kind 1: A_0 in 2^-32 turns and the step in
        2^-40 turns; cos and sin come from an integer table (4096 entries per turn, linear interpolation, error 3e-7).
        Kind 2: the same, a u8 shift, and a residual per column in units of 2^shift * 2^-32 turns.
        The encoder takes the storage with the smallest parameters + corrections on the first points of each chunk
        (compressed). Whole messages against kind 0 only, Ouster frames: -0.3..-2.6% without the range link and
        -0.25..-3.0% with it at 1 mm; -0.35..-4.1% and -0.3..-3.1% at 23 mm.
        The authoritative description of the layout is the comment at the top of cloudini_lib/src/v6_codec.cpp.
    size_d (uvarint)
    d stream: one varint per valid point, zig-zag + 1 of d - prediction, with the chosen V6 predictor on d
        (coded as a column section, see below: an invalid point counts as its prediction)
    corrections: one byte per valid point, (ex + 1) + 3 (ey + 1) + 9 (ez + 1) when all three are in [-1, 1], else 27
    escapes: ex, ey, ez of each point with a 27 as varints

## Choice
Candidate only when height > 1, W >= 16, width * height = number of points and every |q| < 2^22. The encoder keeps
mode 2 for a chunk when its stage-1 size estimate is below that of the best standard predictor (the existing probe
on the prefix of the chunk is the place), else mode 1 as today. So a cloud that does not fit the model (a depth
camera) costs nothing but the probe.
Keep mode 2 only when the estimate is at least 10% below mode 1 (the parameters and the probe noise must be paid for).

## Step 2, only after step 1 round-trips and is measured: link d to an existing range field
ouster-ros clouds carry `range` (UINT32, millimetres). The format allows any integer as d, and D need not have unit
length (the scale S allows up to 320 quantization steps per unit of d; the link is skipped beyond). So when the cloud has an integer field F (take
the one named `range`; verify, do not trust the name) with F = 0 at every invalid point:
- the encoder fits per row p' = O_r + F * D_r by least squares on the rotated points (two unknowns per axis) and
  uses d = F for every valid point;
- the section gets one more header byte: `linked_field` = 1 + the index of F in the field list, 0 = none;
- the integer section of F is left out of the chunk, and the decoder writes d into F for valid points and 0 for
  invalid ones.
Expected from the emulation: e becomes 0 for 98.5-100% of the values on six of the seven Ouster frames, so the
geometry costs almost nothing beyond what `range` costs today. Keep the link only when the probe says it is smaller
than step 1 alone.

## Distances in range steps (encoder only, no change of the format)
A sensor measures ranges in multiples of a step (1 mm, or 8 mm on the 128-row OS0 and OS1 frames here). Without a linked
range field, the fit looks for that step and makes a second model whose distances are numbers of steps:
1. the step is the first peak in the spectrum of the differences between the ranges of neighbors in a row (an unknown
   offset per row cancels out), then refined with differences over longer and longer distances;
2. five rounds: the offset of each row is the circular mean of its ranges modulo the step, every range becomes a number
   of steps, and the lines and azimuths are fitted to these numbers as to a range field.
The encoder keeps the model that saves more on the first points of each chunk. It then counts steps from the coordinates
before quantization. At 1 mm the corrections nearly vanish; at 23 mm a step of 1 mm makes the distances larger than it
saves, and the model with distances in quantization steps stays.

## Azimuths of every cloud (encoder only, no change of the format)
The lines of the rows belong to the sensor, the azimuths of the columns to the cloud: when the rotation is not locked to
the columns, or the driver compensates the motion, they differ from cloud to cloud (JT128 and XT32 bags: up to 0.09
degrees, 15 mm at 10 m), and so does the number of columns. When a kept model stops to describe the clouds, or the width
changes, the encoder fits the azimuths alone: |O + d D| = |p| gives d of a point without the azimuth, and a column takes
the mean angle between the points and the model, over at most 32 rows. If only a few more points are off than in the
cloud of the fit (10% of all), it does so for every next cloud, with residuals of the azimuths of 6 microradians, until
another model is fitted. If not, it is another sensor: the whole model is fitted again when it is time to, and the
azimuths alone are not tried again before that. A model for another width stays until then: that may be one odd cloud.

## Rows from the ring field (flag bit 2 of the spin section)
- A cloud that is not stored row by row, with a field `ring` (INT8 to UINT32, or FLOAT32 with a
  resolution: its quantized values; 0 to 1023): the row of a
  point is its ring. A new column starts where the ring does not go up. For sensors that fire in another order the
  parameters of the model store the place of each ring in a firing, a permutation, and a new column starts where the
  place does not go up. Nothing else tells the grid; the order of the points does not change. No model when the rings
  give less than half a grid.
- Points in the order of their times may be swapped (Argoverse 2: two sensors of 32 rings, returns of one firing and of
  the next ones interleaved). So a `back_step` is stored with the places: how far the place may go back within a column;
  a step up by nearly all the rings is then one column back. The encoder tries 0, then a quarter of the rings.
- The encoder finds the places from the first 32768 points: how often a ring follows another one within 3/8 of a firing,
  less the opposite, is an antisymmetric matrix whose largest eigenvector turns once along the firing. The model keeps
  its places for the next clouds.
- After the flags: 1 + the index of the field, the predictor of the rings, the column of the first point of the chunk,
  and the rings of all points as in a column section. The field has no other section in the chunk.
  The parameters have the number of columns and rings as size. The decoder checks every row and column against them.
- Against the standard predictors of version 7: Hesai sample -44%, XT32 bags -44% to -53%, a 32 x 3600 cloud stored by
  columns -31%, at 1 mm; -21%, -21% to -35% and -15% at 23 mm. Decoding takes 5-14% more time.
- When the last fit gave no model, the encoder looks for the columns only in the clouds with another fit.

## Frame of the cloud (kind of the azimuths + 4) and motion (+ 8)
- A cloud may be in the frame of the robot: the sensor turns about another axis, away from the origin. At the end of the
  parameters: u8 axis (0 z, 1 x, 2 y) and the centre T, 3 varints (2^-12 steps). The coordinate k of the model is
  (k + axis) mod 3 of the cloud, so the arithmetic is the same; T is a part of the constant that rounds the products.
  The direction of the turn and the sign of the axis are in the azimuths and the lines. No other rotation.
- A driver or a data set may move each point to where it is seen from the sensor position at one time. Then the points
  of a column are off that model by up to the way of the vehicle in a turn. With m = Rz(A_c) (O_r + d D_r) and t the
  time of the column, from -1 to 1 over the columns: p = m + (a, b, 0) x m + T + t V, (a, b) = w0 + t w1. After T: V
  (3 varints, 2^-12 steps), w0, w1 (2 each, 2^-30). A rotation about z is part of the azimuths. Nothing per point: t
  comes from the column, and the time within a firing changed nothing in the fit.
- Both sides turn a motion into 7 integers per column (V6SpinMotionColumn), so a point costs 6 more products. The
  decoder checks the numbers against limits that keep the sums below 2^57 and the coordinates below 2^24.
- Fit, only when more than half of a sample of the points (at most 16 rows and 256 columns) is off the plain model by
  more than a step, or there is none, and without a linked range field:
  1. For each axis and direction, with columns that are equal steps of a turn: a point u in the plane across the axis
     has Im((u - T) exp(-i A) conj(n)) = 0 for the direction n of its row, linear in n and in two products of T and n.
     The axis with the smallest median error wins. Only when x, y, z have the same resolution.
  2. Gauss-Newton for T, the azimuths (eliminated) and the lines together, with small weights for the points that stay
     far; fitted in turns they converge slowly. When the median distance is more than a step, also for the motion, from
     there and from the plain model. T.z changes nothing in the fit: it is the median height of the lines at the axis.
  3. The lines and azimuths of all points taken back to the sensor, as in the plain fit, leaving out the points beyond 3
     times the median distance; with range steps too.
  These models are more candidates: one is kept when it saves most on the measured sizes.
- With the azimuths of every cloud, the motion of every cloud: the same steps with the lines fixed. It is kept while its
  measured size is smaller than that of the standard predictors, whatever its misses, until the next whole fit.
- Against version 6 at 1 mm and 23 mm: nuScenes (HDL-32) -49% and -35% (plain model: -6% and -9%), Argoverse 2 -22% and
  -39% (plain: -7% and -7%), with its two sensors taken as one of 64 rings; an Ouster OS1 in the frame of a robot,
  turning about x, -31% and -4% (plain: 0%). No other cloud of the 21 keeps a frame or a motion.
- Decoding nuScenes takes 1.3 times the time of the standard predictors; the OS1, without a motion, 0.95 times. The
  first cloud takes about 35 ms more for the search (131072 points).

## Byte planes and column sections (version 7, with or without the model)
- A stream of varints may be stored as byte planes: the first bytes of all varints, then the second bytes of those that
  have one, and so on (at most 4 bytes per varint; `byte_planes.hpp`). The first bytes and the others are separate
  blocks for stage 2. The number of varints is known, and each plane gives the size of the next, so nothing else is
  stored. A flag says so per stream: x, y, z of the standard predictors, d of the model, and each column section.
- A field of 16 or 32 bits, or a float with a resolution, may be coded in a section of its own at the end of the chunk:
  a predictor, optionally without the points that have no valid position, optionally as byte planes. The chunk lists
  these fields after the geometry (one byte, 0 for none). K and the valid positions are those of the geometry section: a
  chunk with raw geometry has neither.
- Predictors of a section: the value before; the value K points back; the median (LOCO-I) of left, above and above-left in
  rows of K values, where the first value of a row is predicted from the one above it (so that four rows are decoded at
  a time, each one column behind the row above); second order (2 left - the one before it), for time stamps. A point
  that is not coded counts as its prediction for the points after it (for second order, as the value before it).
- The encoder compares all four on two parts of 8192 points of the cloud. A section must save a byte per 256 points
  against the older coding of the field, and the median, slower to decode, 2% against the other predictors.
- Without the link the distances d and a field `range` hold almost the same numbers: when that field is coded with the
  coding of d, ZSTD finds it again in the d stream. The encoder tries this against the best coding of the field alone.
  A point where the two differ breaks two matches with the previous point as predictor, three or four with the others:
  the predictor of d is chosen on the size of both streams together, and so is the model (distances in range steps or in
  quantization steps), where d counts for what it adds to the field.
- The predictor of a chunk is chosen on the whole chunk (before: on its first 4096 points, which are few rows).
- The encoder chooses all this by trial compression, at the probe (first cloud, then every 16): planes only when they save
  more than 1/256 of the stream and 16 bytes.
