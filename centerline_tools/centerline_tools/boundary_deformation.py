"""Offline geometry, raster validation and session I/O for the IFAC boundary editor."""

from dataclasses import asdict, dataclass
import hashlib
from pathlib import Path

import cv2
import numpy as np
from scipy.ndimage import distance_transform_edt
import yaml

from . import global_raceline_optimizer as opt


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


@dataclass(frozen=True)
class Boundary:
    name: str
    xy: np.ndarray

    def __post_init__(self):
        following = np.roll(self.xy, -1, axis=0)
        lengths = np.linalg.norm(following - self.xy, axis=1)
        object.__setattr__(self, 'stations', np.r_[0., np.cumsum(lengths)])
        object.__setattr__(self, 'vectors', following - self.xy)

    @property
    def length(self):
        return self.stations[-1]

    def at(self, station):
        station = np.asarray(station) % self.length
        index = np.searchsorted(self.stations, station, side='right') - 1
        fraction = (station - self.stations[index]) / np.diff(self.stations)[index]
        return self.xy[index] + fraction[..., None] * self.vectors[index]

    def normal_into_track(self, station, half_window):
        tangent = self.at(station + half_window) - self.at(station - half_window)
        normal = np.stack((-tangent[..., 1], tangent[..., 0]), axis=-1)
        norm = np.linalg.norm(normal, axis=-1, keepdims=True)
        if np.any(norm < 1e-8):
            raise ValueError('Boundary direction is indeterminate near the selected point.')
        return (1 if self.name == 'outer' else -1) * normal / norm

    def projections(self, xy):
        fraction = np.clip(np.sum((xy - self.xy) * self.vectors, axis=1)
                           / np.sum(self.vectors**2, axis=1), 0., 1.)
        stations = self.stations[:-1] + fraction * np.diff(self.stations)
        distance = np.linalg.norm(self.xy + fraction[:, None] * self.vectors - xy, axis=1)
        return stations, distance



@dataclass(frozen=True)
class Deformation:
    id: str
    boundary: str
    a_m: float
    p_m: float
    b_m: float
    direction: str
    displacement_m: float


@dataclass
class Preview:
    section: np.ndarray
    changed_section: np.ndarray
    image: np.ndarray
    added: np.ndarray
    removed: np.ndarray
    checks: dict
    errors: list


@dataclass
class ComposedPreview:
    sections: list
    image: np.ndarray
    added: np.ndarray
    removed: np.ndarray
    checks: dict
    errors: list


def tapered_offsets(progress, peak, span):
    """Quintic smoothstep on each side, with zero slope and curvature at joins."""
    fraction = np.where(progress <= peak, progress / peak,
                        (span - progress) / (span - peak))
    return fraction**3 * (10. + fraction * (-15. + 6. * fraction))


class TrackMap:
    def __init__(self, map_yaml, centerline_csv, raceline_csv, clearance_m=0.25):
        self.map_yaml = Path(map_yaml).resolve()
        self.raw = yaml.safe_load(self.map_yaml.read_text())
        self.metadata = opt.MapMetadata.from_yaml(self.map_yaml)
        self.step = self.metadata.resolution_m
        if self.metadata.origin_yaw_rad != 0:
            raise ValueError('This workbench expects an axis-aligned map (origin yaw zero).')
        if self.raw.get('mode', 'trinary') != 'trinary' or self.raw.get('negate', 0) not in (0, 1):
            raise ValueError('Expected trinary occupancy and negate 0 or 1.')
        self.free_thresh = float(self.raw['free_thresh'])
        if not 0 < self.free_thresh < float(self.raw['occupied_thresh']) < 1:
            raise ValueError('Invalid occupancy thresholds.')
        if not np.isfinite(clearance_m) or clearance_m <= 0:
            raise ValueError('Minimum clearance must be positive and finite.')
        self.clearance_m = float(clearance_m)
        image_path = (self.map_yaml.parent / self.raw['image']).resolve()
        sources = {'map_yaml': self.map_yaml, 'map_image': image_path,
                   'centerline': Path(centerline_csv).resolve(), 'raceline': Path(raceline_csv).resolve()}
        self.source = {key: {'path': str(path), 'sha256': sha256(path)} for key, path in sources.items()}
        image = cv2.imread(str(image_path), cv2.IMREAD_UNCHANGED)
        if image is None or image.ndim != 2 or image.dtype != np.uint8:
            raise ValueError('Expected an 8-bit grayscale source map.')
        self.image = np.flipud(image).copy()
        self.white, self.black = (0, 255) if self.raw.get('negate') else (255, 0)
        self.free = self.free_cells(self.image)
        self.centerline = opt.load_path_csv(sources['centerline'])
        self.raceline = opt.load_path_csv(sources['raceline'])
        self.references = {
            name: self.indices(opt.densify_closed_path(points, self.step / 2))
            for name, points in [('centerline', self.centerline), ('raceline', self.raceline)]
        }
        _, labels = cv2.connectedComponents(self.free.astype('uint8'), connectivity=4)
        ids = np.unique(labels[self.references['raceline']])
        if len(ids) != 1 or ids[0] == 0:
            raise ValueError('The raceline must lie inside one connected free-space corridor.')
        self.corridor = labels == ids[0]
        contours, hierarchy = self.contours(self.corridor)
        parents = hierarchy[:, 3]
        outer = np.flatnonzero(parents == -1)
        inner = np.flatnonzero((parents != -1) &
                               np.array([cv2.contourArea(c) >= 1 / self.step**2 for c in contours]))
        if len(outer) != 1 or len(inner) != 1 or parents[inner[0]] != outer[0]:
            raise ValueError('Expected one outer wall and one inner island of at least 1 m².')
        self.hole_count = int(np.count_nonzero(parents != -1))
        self.untouched_holes = np.zeros_like(self.corridor)
        for index in np.flatnonzero((parents != -1) & (np.arange(len(contours)) != inner[0])):
            xy = self.origin + (contours[index][:, 0, :] + .5) * self.step
            self.untouched_holes |= self.raster_polygon(xy) & ~self.corridor
        self.boundaries = {}
        for name, index in [('outer', outer[0]), ('inner', inner[0])]:
            # Pixel walks can backtrack around one-pixel spurs. Simplify the
            # editing geometry inside one pixel; the source raster stays intact.
            contour = cv2.approxPolyDP(contours[index], .75, True)
            xy = self.origin + (contour[:, 0, :] + .5) * self.step
            if opt.signed_area(xy) < 0:
                xy = xy[::-1]
            xy = np.roll(xy, -np.lexsort((xy[:, 1], xy[:, 0]))[0], axis=0)
            if opt.first_self_intersection(xy) is not None:
                raise ValueError(f'The source {name} wall has ambiguous topology.')
            self.boundaries[name] = Boundary(name, xy)

    @property
    def origin(self):
        return np.array([self.metadata.origin_x_m, self.metadata.origin_y_m])

    @property
    def extent(self):
        height, width = self.image.shape
        x, y = self.origin
        return [x, x + width * self.step, y, y + height * self.step]

    def free_cells(self, image):
        occupancy = np.abs(image.astype(float) - self.white) / 255.
        return occupancy < self.free_thresh

    @staticmethod
    def contours(mask):
        points, hierarchy = cv2.findContours(mask.astype('uint8'), cv2.RETR_CCOMP, cv2.CHAIN_APPROX_NONE)
        return points, hierarchy[0] if hierarchy is not None else np.empty((0, 4), dtype=int)

    def indices(self, xy):
        rc = np.floor(self.metadata.world_to_grid(xy)).astype(int)
        if np.any(rc < 0) or np.any(rc >= self.image.shape):
            raise ValueError('Geometry leaves the source map.')
        return tuple(rc.T)

    def snap(self, xy):
        projections = {name: edge.projections(xy) for name, edge in self.boundaries.items()}
        choices = sorted((float(distance.min()), name) for name, (_, distance) in projections.items())
        error, name = choices[0]
        if error > .50:
            raise ValueError('Click within 0.50 m of the selected track wall. Zoom for precision.')
        if choices[1][0] - error < 2 * self.step:
            raise ValueError('Click is ambiguous between the two track walls.')
        edge = self.boundaries[name]
        stations, distances = projections[name]
        station = stations[np.argmin(distances)]
        # Ignore local duplicate projections, including around the seam.
        separation = np.abs((stations - station + edge.length / 2) % edge.length - edge.length / 2)
        distant = separation > max(.35, 3 * error)
        if np.any(distances[distant] < error + self.step):
            raise ValueError('Click is ambiguous between two branches of this track wall.')
        return name, float(station % edge.length)

    def arc(self, boundary, a, b):
        edge = self.boundaries[boundary]
        if not all(np.isfinite(s) and 0 <= s < edge.length for s in (a, b)):
            raise ValueError('A and B stations must be within the selected wall length.')
        forward = (b - a) % edge.length
        if abs(forward - edge.length / 2) < 2 * self.step:
            raise ValueError('A and B define two equally long arcs. Move one endpoint.')
        sign = 1 if forward < edge.length / 2 else -1
        span = min(forward, edge.length - forward)
        if span < 8 * self.step:
            raise ValueError('A to B must span at least eight map pixels.')
        return edge, sign, span

    def raster_polygon(self, xy):
        # Contours use free-cell centers. Keep subpixel precision in fillPoly.
        grid = (xy - self.origin) / self.step - .5
        vertices = np.rint(grid * 256).astype('int32')
        raster = np.zeros(self.image.shape, dtype='uint8')
        cv2.fillPoly(raster, [vertices], 1, shift=8)
        return raster.astype(bool)

    def deformation_section(self, edit):
        """Compute the tapered wall geometry without rasterizing or validating it."""
        if not edit.id or edit.boundary not in self.boundaries or edit.direction not in ('inward', 'outward'):
            raise ValueError('An ID, track wall and inward/outward direction are required.')
        if not np.isfinite(edit.displacement_m) or edit.displacement_m < self.step:
            raise ValueError('Magnitude must be finite and at least one map pixel.')
        edge, sign, span = self.arc(edit.boundary, edit.a_m, edit.b_m)
        if not np.isfinite(edit.p_m) or not 0 <= edit.p_m < edge.length:
            raise ValueError('P station must be within the selected wall length.')
        peak = ((edit.p_m - edit.a_m) * sign) % edge.length
        if not 4 * self.step <= peak <= span - 4 * self.step:
            raise ValueError('P must lie inside the highlighted arc, four pixels from A and B.')
        along = ((edge.stations[:-1] - edit.a_m) * sign) % edge.length
        # Retain exact source vertices in the active arc plus dense samples and P.
        interior = np.r_[along[(along > 0) & (along < span)],
                         np.arange(self.step / 2, span, self.step / 2)]
        anchors = np.array([0., peak, span])
        interior = np.sort(interior[np.min(abs(interior[:, None] - anchors), axis=1) > 1e-6])
        interior = interior[np.r_[True, np.diff(interior) > 1e-6]] if len(interior) else interior
        progress = np.sort(np.r_[anchors, interior])
        stations = edit.a_m + sign * progress
        section = edge.at(stations)
        inward = 1 if edit.direction == 'inward' else -1
        normal = edge.normal_into_track(stations, 4 * self.step)
        changed = section + normal * (inward * edit.displacement_m *
                                      tapered_offsets(progress, peak, span))[:, None]
        changed[[0, -1]] = section[[0, -1]]
        return edge, span, along, section, changed

    def preview(self, edit):
        edge, span, along, section, changed = self.deformation_section(edit)
        inward = 1 if edit.direction == 'inward' else -1
        order = np.argsort(along)
        suffix = edge.xy[order[along[order] > span + 1e-6]]
        loop = np.vstack((changed, suffix))
        self.indices(loop)
        other = self.boundaries['outer' if edit.boundary == 'inner' else 'inner']
        outer, inner = (loop, other.xy) if edit.boundary == 'outer' else (other.xy, loop)
        polygon = outer.astype('float32')
        inner_end = np.roll(inner, -1, axis=0)
        low, high = np.minimum(inner, inner_end), np.maximum(inner, inner_end)
        if opt.first_self_intersection(loop) is not None:
            raise ValueError('The edited wall crosses itself.')
        if any(cv2.pointPolygonTest(polygon, tuple(xy), False) <= 0 for xy in inner):
            raise ValueError('The edited wall touches or crosses the opposite wall.')
        for a, b in zip(outer, np.roll(outer, -1, axis=0)):
            overlap = np.all(low <= np.maximum(a, b), axis=1) & np.all(high >= np.minimum(a, b), axis=1)
            if any(opt._segments_intersect(a, b, inner[i], inner_end[i]) for i in np.flatnonzero(overlap)):
                raise ValueError('The edited wall touches or crosses the opposite wall.')
        before = self.raster_polygon(edge.xy)
        after = self.raster_polygon(loop)
        if edit.boundary == 'inner':
            before, after = ~before, ~after
        strip = self.raster_polygon(np.vstack((section, changed[::-1])))
        added = after & ~before & strip
        removed = before & ~after & strip
        # Retain exact source pixels outside the swept strip. Clean only
        # raster slivers no more than two pixels from a changed cell.
        seed = self.references['raceline']
        if inward > 0:
            added[:] = False
            removed &= self.corridor
            _, regions = cv2.connectedComponents((self.corridor & ~removed).astype('uint8'), connectivity=4)
            slivers = self.corridor & ~removed & (regions != regions[seed][0])
            near = cv2.dilate(removed.astype('uint8'), np.ones((5, 5), 'uint8')).astype(bool)
            if np.all(~slivers | near):
                removed |= slivers
        else:
            removed[:] = False
            added &= ~(self.free | self.untouched_holes)
            _, regions = cv2.connectedComponents((self.corridor | added).astype('uint8'), connectivity=4)
            added &= regions[seed][0] == regions
            _, old_walls = cv2.connectedComponents((~self.corridor).astype('uint8'), connectivity=8)
            _, walls = cv2.connectedComponents((~(self.corridor | added)).astype('uint8'), connectivity=8)
            # If freeing the wall isolated a thin remnant, free that remnant
            # only when the largest surviving piece of its wall stays intact.
            near = cv2.dilate(added.astype('uint8'), np.ones((5, 5), 'uint8')).astype(bool)
            fragments = walls[near & (walls != 0)]
            sizes = np.bincount(walls.ravel())
            for fragment in np.unique(fragments):
                cells = walls == fragment
                if sizes[fragment] <= 16 and np.all(~cells | near):
                    parent = old_walls[cells][0]
                    if np.any((old_walls == parent) & (walls != 0) & ~cells):
                        added |= cells & ~(self.free | self.untouched_holes)
        image, actual, checks, errors = self.check_raster(added, removed)
        peak_checks, peak_errors = self.check_peak(edit, actual)
        checks.update(peak_checks)
        return Preview(section, changed, image, added, removed, checks, errors + peak_errors)

    def check_raster(self, added, removed):
        seed = self.references['raceline']
        image = self.image.copy()
        image[added], image[removed] = self.white, self.black
        expected = (self.corridor | added) & ~removed
        free = self.free_cells(image)
        _, labels = cv2.connectedComponents(free.astype('uint8'), connectivity=4)
        label = labels[seed][0]
        actual = (labels == label) if label else np.zeros_like(free)
        _, hierarchy = self.contours(actual)
        errors = []
        topology_ok = np.array_equal(expected, actual) and np.count_nonzero(hierarchy[:, 3] != -1) == self.hole_count
        if not topology_ok:
            errors.append('The raster corridor disconnected, merged, or changed its hole count '
                          f'({self.hole_count} to {np.count_nonzero(hierarchy[:, 3] != -1)} holes, '
                          f'{np.count_nonzero(expected != actual)} unexpected cells).')
        if not (np.any(added) or np.any(removed)):
            errors.append('No occupancy cells changed. Use a larger displacement.')
        clearance = distance_transform_edt(actual) * self.step
        minima = {name: max(0., float(np.min(clearance[indices]) - self.step * np.sqrt(2)))
                  for name, indices in self.references.items()}
        for name, value in minima.items():
            if value < self.clearance_m:
                errors.append(f'{name.capitalize()} clearance {value:.3f} m is below {self.clearance_m:.3f} m.')

        checks = {
            'topology_preserved': bool(topology_ok), 'continuous_non_intersecting_wall': True,
            'map_shape_pixels': list(image.shape), 'resolution_m': self.step,
            'origin': list(self.raw['origin']), 'added_free_cells': int(np.count_nonzero(added)),
            'removed_free_cells': int(np.count_nonzero(removed)), 'required_clearance_m': self.clearance_m,
            'minimum_clearance_m': minima,
        }
        return image, actual, checks, errors


    def check_peak(self, edit, actual):
        errors = []
        edge = self.boundaries[edit.boundary]
        requested = edit.displacement_m if edit.direction == "inward" else -edit.displacement_m
        point = edge.at(edit.p_m)
        ray = edge.normal_into_track(edit.p_m, 4 * self.step)
        samples = np.linspace(min(0., requested) - 3 * self.step, max(0., requested) + 3 * self.step,
                              int(np.ceil((abs(requested) + 6 * self.step) / (self.step / 8))) + 1)
        where = self.indices(point + samples[:, None] * ray)

        def transition(mask, target):
            values = mask[where]
            starts = np.flatnonzero(~values[:-1] & values[1:])
            crossings = (samples[starts] + samples[starts + 1]) / 2
            return float(crossings[np.argmin(abs(crossings - target))]) if len(crossings) else None

        start = transition(self.corridor, 0.)
        end = transition(actual, requested)
        measured = None if start is None or end is None else end - start
        tolerance = 2 * self.step
        if (measured is None or measured * requested <= 0 or abs(measured - requested) > tolerance
                or abs(start) > tolerance or abs(end - requested) > tolerance):
            errors.append('Peak occupancy transition does not match the requested displacement within two pixels.')
        return {'peak_raster_displacement_signed_m': measured,
                'peak_raster_tolerance_m': tolerance}, errors

    def compose(self, edits):
        """Apply independent sections to the original raster, then validate the union."""
        if not edits or len({edit.id for edit in edits}) != len(edits):
            raise ValueError('Provide at least one deformation with a unique ID.')
        added = np.zeros_like(self.corridor)
        removed = np.zeros_like(self.corridor)
        occupied_strip = np.zeros_like(self.corridor)
        intervals = {name: [] for name in self.boundaries}
        previews = []
        errors = []
        for number, edit in enumerate(edits, 1):
            edge, sign, span = self.arc(edit.boundary, edit.a_m, edit.b_m)
            start = edit.a_m if sign > 0 else edit.b_m
            # Express every arc in increasing station, splitting at the seam.
            end = start + span
            ranges = [(start, min(end, edge.length))]
            if end > edge.length:
                ranges.append((0., end - edge.length))
            if any(max(a, c) < min(b, d) for a, b in ranges for c, d in intervals[edit.boundary]):
                errors.append(f'D{number} overlaps another section on the {edit.boundary} wall.')
            intervals[edit.boundary].extend(ranges)
            try:
                preview = self.preview(edit)
            except ValueError as exc:
                raise ValueError(f'D{number}: {exc}') from exc
            strip = self.raster_polygon(np.vstack((preview.section, preview.changed_section[::-1])))
            strip |= preview.added | preview.removed
            padded = cv2.dilate(strip.astype('uint8'), np.ones((3, 3), 'uint8')).astype(bool)
            if np.any(strip & occupied_strip):
                errors.append(f'D{number} touches another deformation. Leave a gap between edits.')
            occupied_strip |= padded
            added |= preview.added
            removed |= preview.removed
            previews.append((preview.section, preview.changed_section))
            errors.extend(f'D{number}: {error}' for error in preview.errors)
        image, actual, checks, combined_errors = self.check_raster(added, removed)
        peaks = {}
        for number, edit in enumerate(edits, 1):
            peaks[edit.id], peak_errors = self.check_peak(edit, actual)
            errors.extend(f'D{number}, combined map: {error}' for error in peak_errors)
        checks['deformations'] = peaks
        return ComposedPreview(previews, image, added, removed, checks, errors + combined_errors)


def export_session(track, edits, output, save_preview):
    preview = track.compose(edits)
    if preview.errors:
        raise ValueError(' '.join(preview.errors))
    for source in track.source.values():
        if sha256(Path(source['path'])) != source['sha256']:
            raise ValueError('A source asset changed since opening this workbench.')
    output = Path(output)
    output.mkdir(parents=True, exist_ok=False)
    image = output / 'deformed_map.png'
    if not cv2.imwrite(str(image), np.flipud(preview.image)):
        raise OSError('Could not write deformed map PNG.')
    map_path = output / 'deformed_map.yaml'
    map_path.write_text(yaml.safe_dump(dict(track.raw, image=image.name), sort_keys=True))
    picture = output / 'preview.png'
    save_preview(track, edits, preview, picture)
    session = {
        'format_version': 2, 'source': track.source, 'required_clearance_m': track.clearance_m,
        'deformations': [dict(asdict(edit), anchors_xy_m={
            key: track.boundaries[edit.boundary].at(getattr(edit, key + '_m')).tolist()
            for key in ('a', 'p', 'b')
        }) for edit in edits],
        'validation': dict(preview.checks, status='PASS'),
        'outputs': {path.name: sha256(path) for path in (image, map_path, picture)},
    }
    path = output / 'session.yaml'
    path.write_text(yaml.safe_dump(session, sort_keys=True))
    return path


def open_session(path):
    path = Path(path).resolve()
    raw = yaml.safe_load(path.read_text())
    if not isinstance(raw, dict) or raw.get('format_version') not in (1, 2):
        raise ValueError('Expected a version 1 or 2 deformation session.')
    sources = raw['source']
    track = TrackMap(*(sources[key]['path'] for key in ('map_yaml', 'centerline', 'raceline')),
                     clearance_m=raw['required_clearance_m'])
    if track.source != sources:
        raise ValueError('Session source paths or hashes no longer match.')
    for name in ('deformed_map.yaml', 'deformed_map.png'):
        if sha256(path.parent / name) != raw['outputs'][name]:
            raise ValueError(f'Exported {name} has changed since the session was saved.')
    edits = []
    for record in raw['deformations']:
        fields = dict(record)
        anchors = fields.pop('anchors_xy_m')
        edit = Deformation(**fields)
        if edit.boundary not in track.boundaries or any(not np.allclose(
                anchors[key], track.boundaries[edit.boundary].at(getattr(edit, key + '_m')),
                atol=1e-8, rtol=0.) for key in ('a', 'p', 'b')):
            raise ValueError(f'Saved anchors no longer match for deformation {edit.id}.')
        edits.append(edit)
    preview = track.compose(edits)
    raster = cv2.imread(str(path.parent / 'deformed_map.png'), cv2.IMREAD_UNCHANGED)
    if preview.errors or not np.array_equal(np.flipud(preview.image), raster):
        raise ValueError('Saved deformed map does not match the validated edits.')
    return track, tuple(edits)
