# ===== BEGIN Connor's solution: Vector_Creation (target_vector_creator.py) =====
"""
Target_vector_creation.py - goal pixel -> yaw change, elevation change, travel distance.

    yaw_deg, elev_change_m, travel_m = target_vector(x_pix_cord, y_pix_cord, goal_type, goal_height_px)

Inputs
    x_pix_cord, y_pix_cord  goal center pixel (x right, y down, 0,0 = top-left):
                            the MIDDLE of the goal's bounding box, so the goal's top is
                            half its height above y and its bottom half its height below
    goal_type               "square", "triangle", "circle" or "balloon"
    goal_height_px          goal height in pixels, measured down the goal's vertical
                            CENTER LINE (see "Measuring the height" below).
                            Needed: position alone can't tell near from far.

Returns
    yaw_deg        degrees to turn (+ right, - left)
    elev_change_m  meters to climb (+) or descend (-) to be level with the goal's
                   opening center (box middle minus AIM_BELOW_MIDDLE_M)
    travel_m       meters to travel forward once at the target yaw and elevation

Steps
    1. undistort: fisheye pixel -> flat-lens coordinates (direction to the goal)
    2. distance: find the depth at which the goal (known real height) would look
       goal_height_px tall through this lens
    3. transform the estimated midpoint from camera coordinates to the configured
       body origin, then apply the opening offset along body up
    4. derive yaw, elevation change and horizontal travel from that aim point

Measuring the height (center line, not the bounding box)
    find_depth() assumes goal_height_px is measured straight down the target's
    vertical center line: from its top to its bottom through its middle x. For a
    target measured that way the result is exact.
    If you pass the full BOUNDING BOX height instead, targets near the edges and
    corners of the image read CLOSER than they are, because the fisheye bends the
    target and its box comes out taller than its center line. Near the image center
    there is almost no difference; near a corner it can be ~14% short (e.g. a square
    at pixel (98, 786), 40 px tall: 11.68 m from the center line vs 13.61 m when the
    box bending is accounted for).
    The box is also too tall when the target is turned away from the camera (seen
    from the side): its near edge is closer, looks taller, and sets the box height,
    so the distance comes out as roughly the distance to the near edge.
    Fix: have the goal finder measure the height in the target's center column
    (first target pixel from the top and last from the bottom at the middle x).
    That matches what this script expects and removes both errors.

Assumes an upright goal. An applied camera pose expresses the opening
relative to the body origin.
"""
import math


class VectorCreator:
    # ADAPTED: calibration and dimensions come from the runtime lens.
    def __init__(self, lens, sizes, origin=None, pass_through_margin_m=0.0,
                 triangle_point_down=True, mount=None):
        self.lens = lens
        self.IMAGE_WIDTH, self.IMAGE_HEIGHT = lens.width, lens.height
        self.FX, self.FY = lens.K[0, 0], lens.K[1, 1]
        self.CX, self.CY = lens.K[0, 2], lens.K[1, 2]
        self.DIST = lens.D.ravel().tolist()
        self.K1, self.K2, self.K3, self.K4 = self.DIST
        self.ORIGIN_X, self.ORIGIN_Y = origin or (None, None)
        self.PASS_THROUGH_MARGIN_M = pass_through_margin_m
        self.sizes = sizes
        # Preserve camera-relative behavior for a placeholder mount. A modeled
        # pose can be applied without making a physical calibration claim.
        self.mount = (mount if mount is not None
                      and (mount.calibrated or mount.pose_estimated) else None)
        # ADAPTED: use measured outer sizes (configs/target_sizes.json); Connor used square .6096,
        # circle .9271 (inside diameter), triangle 1.5146, balloon .762.
        self.TARGET_HEIGHT_M = {label: s.get('height_m', s['width_m'])
                                for label, s in sizes.items()}
        for label in sizes:
            self.TARGET_HEIGHT_M.setdefault(label.split('_')[-1], self.TARGET_HEIGHT_M[label])
        # ADAPTED: point-down centroid is H/6 above the box middle.
        self.AIM_BELOW_MIDDLE_M = {
            label: (-1 if triangle_point_down else 1) * h / 6
            if label.endswith('triangle') else 0.0
            for label, h in self.TARGET_HEIGHT_M.items()}
        self._mount_up_unit = (self.mount.camera_direction((0, 0, 1.0))
                               if self.mount is not None else None)
        if self.mount is None and (self.ORIGIN_X is not None or self.ORIGIN_Y is not None):
            ox = self.CX if self.ORIGIN_X is None else self.ORIGIN_X
            oy = self.CY if self.ORIGIN_Y is None else self.ORIGIN_Y
            self._xo, self._yo = self.pixel_to_flat(ox, oy)
        else:
            self._xo, self._yo = 0.0, 0.0
        self._atan_xo = math.atan(self._xo)

    # ADAPTED: flight-loop wrapper; box middle + centre-line height in, None when unusable.
    def vector_for(self, label, box, center_height_px=None, *, triangle_point_down=None):
        if box[1] <= 1 or box[3] >= self.IMAGE_HEIGHT - 1:
            return None  # The visible height cannot determine metric guidance.
        h = box[3] - box[1] if center_height_px is None else center_height_px
        try:
            result = self.target_vector((box[0]+box[2])/2, (box[1]+box[3])/2, label, h,
                                        triangle_point_down=triangle_point_down)
            if not all(math.isfinite(v) for v in result):
                return None
            return dict(zip(('yaw_deg', 'elev_m', 'travel_m'), result))
        except (ValueError, KeyError, ZeroDivisionError, OverflowError):
            return None

    def _bend(self, x, y):
        """Flat-lens coordinates -> fisheye coordinates (both in units of f)."""
        r = math.hypot(x, y)
        if r < 1e-12:
            return x, y
        t = math.atan(r)
        t2 = t * t
        s = t * (1 + t2 * (self.K1 + t2 * (self.K2 + t2 * (self.K3 + t2 * self.K4)))) / r
        return x * s, y * s


    def flat_to_pixel(self, x, y):
        """Flat-lens coordinates -> pixel."""
        xb, yb = self._bend(x, y)
        return self.FX * xb + self.CX, self.FY * yb + self.CY


    def pixel_to_flat(self, u, v):
        """Pixel -> flat-lens coordinates (undistort). (x, y, 1) is the direction of the
        light that hit this pixel: x right, y down, per 1 unit forward."""
        x, y, z = self.lens.rays([[u, v]])[0]
        return float(x / z), float(y / z)

    def find_depth(self, xf, yf, goal_type, goal_height_px):
        """Fit the projected height of an upright segment through the target midpoint."""
        height = self.TARGET_HEIGHT_M[goal_type]
        half_h = height * 0.5
        if self._mount_up_unit is None:
            dx, dy, dz = 0.0, -half_h, 0.0
        else:
            ux, uy, uz = self._mount_up_unit
            dx, dy, dz = ux * half_h, uy * half_h, uz * half_h
        depth = max(self.FY * height / goal_height_px, abs(dz) + 1e-6)
        for _ in range(30):
            x, y = xf * depth, yf * depth
            top = self.flat_to_pixel((x + dx) / (depth + dz), (y + dy) / (depth + dz))[1]
            bottom = self.flat_to_pixel((x - dx) / (depth - dz), (y - dy) / (depth - dz))[1]
            new = depth * abs(bottom - top) / goal_height_px
            if not math.isfinite(new) or new <= abs(dz):
                raise ValueError("target depth is outside the upright-height model")
            if abs(new - depth) < 1e-6 * depth:
                return new
            depth = new
        return depth

    #############################################
    #### ---------- main function ---------- ####
    #############################################
    def target_vector(self, x_pix_cord, y_pix_cord, goal_type, goal_height_px, *,
                      triangle_point_down=None):
        if goal_type not in self.TARGET_HEIGHT_M:
            raise ValueError(f"unknown goal_type {goal_type!r}, use one of {list(self.TARGET_HEIGHT_M)}")
        if goal_height_px <= 0:
            raise ValueError("goal_height_px must be > 0")
        xf, yf = self.pixel_to_flat(x_pix_cord, y_pix_cord)
        depth = self.find_depth(xf, yf, goal_type, goal_height_px)
        aim_below_middle = self.AIM_BELOW_MIDDLE_M[goal_type]
        if triangle_point_down is not None and goal_type.endswith('triangle'):
            aim_below_middle = (-1 if triangle_point_down else 1) * self.TARGET_HEIGHT_M[goal_type] / 6

        right, down = xf * depth, yf * depth
        if self.mount is not None:
            forward, right, up = self.mount.transform((right, down, depth))
            if forward <= 1e-6:
                raise ValueError("target is not ahead of body reference")
            up -= aim_below_middle
            return (math.degrees(math.atan2(right, forward)), float(up),
                    math.hypot(right, forward) + self.PASS_THROUGH_MARGIN_M)

        # An explicit pixel origin is supported for camera-relative callers.
        yaw = math.degrees(math.atan2(xf, 1) - self._atan_xo)
        up = (self._yo - yf) * depth - aim_below_middle
        return yaw, up, math.hypot(right, depth) + self.PASS_THROUGH_MARGIN_M
# ===== END Connor's solution =====
