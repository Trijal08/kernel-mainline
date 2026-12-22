.. SPDX-License-Identifier: GPL-2.0

Samsung GDC distortion correction driver
========================================

The geometric distortion correction (GDC) processor of Samsung camera back
ends, found in Google Tensor G4, warps a YUV 4:2:0 frame through a grid of
vertex displacements. It is a memory-to-memory device: a frame queued on the
output queue comes out on the capture queue warped, at the same size and in
the same format.

The warp is set with the V4L2_CID_EXYNOS_GDC_DISPLACEMENT_MAP control, an
array of 65 x 65 u32 elements: the vertices of a grid of 64 x 64 equal cells
laid over the frame, row by row from the top left. The vertex in row ``r`` and
column ``c`` sits at pixel (``c * width / 64``, ``r * height / 64``) of the
captured frame, and the pixel there is taken from the output frame at that
position plus the vertex's displacement. Between vertices the displacement is
interpolated.

Each element packs the displacement as two signed 12.4 fixed point numbers, in
pixels::

    .----------------------.--------..----------------------.--------.
    |        31~20         | 19~16  ||        15~4          |  3~0   |
    |  (signed integer)    | (frac) ||  (signed integer)    | (frac) |
    '----------------------'--------''----------------------'--------'
    <-------------------------------><------------------------------->
                 Y displacement                X displacement

A map of zeros, the default, leaves the frame as it is. The hardware has no
room for the displacement of the last vertex, at the bottom right; it is
ignored.

The map can be changed for every frame through the request API, or set while
streaming, in which case it applies from the next frame the driver starts.
