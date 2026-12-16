#!/usr/bin/env python3
"""Preview and export offline IFAC track-wall deformations."""

import argparse
from dataclasses import replace
from datetime import datetime, timezone
from pathlib import Path
from textwrap import fill
from uuid import uuid4

import numpy as np
import yaml

from centerline_tools.boundary_deformation import (
    Deformation, TrackMap, export_session, open_session,
)
from centerline_tools.raceline_workbench_view import zoom_at_cursor


HERE = Path(__file__).resolve().parent
IFAC = HERE / 'output_backup/ifac_roboracer'
ORIGINAL_MAP = HERE.parent / 'f1tenth_gym_ros/maps/ifac_roboracer.yaml'
OUTPUT = HERE / 'centerline_output/deformations'


def draw_map(axis, track, preview=None, original=False, selected=None):
    axis.imshow(track.image if original or preview is None else preview.image,
                origin='lower', extent=track.extent, cmap='gray', vmin=0, vmax=255)
    for name, edge in track.boundaries.items():
        closed = np.vstack((edge.xy, edge.xy[0]))
        axis.plot(*closed.T, color='#ad40cf', lw=.8, label='Original walls' if name == 'outer' else None)
    for xy, label, style in ((track.centerline, 'Centerline', '--'), (track.raceline, 'Raceline', '-')):
        axis.plot(*np.vstack((xy, xy[0])).T, style, lw=.9, label=label)
    if preview is not None:
        for index, (section, changed) in enumerate(preview.sections):
            active = index == selected
            axis.plot(*(section if original else changed).T,
                      color='gold' if active else '#42e395', lw=2 if active else 1.4,
                      label='Edited wall' if active else None)

        if not original:
            from matplotlib.colors import ListedColormap
            delta = np.where(preview.added, 1, np.where(preview.removed, 2, 0))
            axis.imshow(np.ma.masked_equal(delta, 0), origin='lower', extent=track.extent,
                        cmap=ListedColormap(['#32cae1', '#ff5544']), vmin=1, vmax=2, alpha=.72)

    axis.set(xlabel='Map x [m]', ylabel='Map y [m]', aspect='equal')


def save_preview(track, edits, preview, output):
    from matplotlib.figure import Figure
    from matplotlib.backends.backend_agg import FigureCanvasAgg

    figure = Figure(figsize=(11, 6), constrained_layout=True)
    FigureCanvasAgg(figure)
    margin = max(.9, 2 * max(edit.displacement_m for edit in edits))
    points = np.vstack([section for section, _ in preview.sections])
    low, high = points.min(axis=0) - margin, points.max(axis=0) + margin
    for axis, original in zip(figure.subplots(1, 2), (True, False)):
        draw_map(axis, track, preview, original=original)
        axis.set(xlim=(low[0], high[0]), ylim=(low[1], high[1]))
        axis.set_title('Original occupancy' if original else 'Edited occupancy')
        for index, edit in enumerate(edits, 1):
            axis.annotate(f'D{index}', track.boundaries[edit.boundary].at(edit.p_m),
                          bbox=dict(facecolor='white', alpha=.9, pad=2))
        axis.legend(loc='best', fontsize=8)
    figure.suptitle(f'{len(edits)} IFAC wall deformation(s)\n'
                    'Cyan shows newly free cells. Red shows newly occupied cells.')
    figure.savefig(output, dpi=145)


def mark_anchors(axis, track, wall, stations):
    if wall is None:
        return
    for label, station in zip('ABP', stations):
        if station is not None:
            x, y = track.boundaries[wall].at(station)
            axis.plot(x, y, 'o', mfc='white', mec='black', ms=7, zorder=5,
                      gid=f'anchor-{label}')
            axis.annotate(label, (x, y), xytext=(6, 6), textcoords='offset points',
                          color='black', bbox=dict(facecolor='white', alpha=.9, pad=1), zorder=6)


class Editor:
    """An ordered collection with one selected edit and reversible changes."""

    def __init__(self, track, edits=()):
        self.track = track
        self.edits = tuple(edits)
        self.selected = 0 if self.edits else None
        self.previous = []
        self.pending = []
        self.wall = None

    @property
    def edit(self):
        return self.edits[self.selected] if self.selected is not None else None

    def select(self, index):
        self.selected = index
        self.pending = []
        self.wall = None

    def change(self, edit):
        if edit != self.edit:
            self.previous.append((self.edits, self.selected))
            if self.selected is None:
                self.edits += (edit,)
                self.selected = len(self.edits) - 1
            elif edit is None:
                self.edits = self.edits[:self.selected] + self.edits[self.selected + 1:]
                self.selected = min(self.selected, len(self.edits) - 1) if self.edits else None
            else:
                index = self.selected
                self.edits = self.edits[:index] + (edit,) + self.edits[index + 1:]
        self.select(self.selected)

    def with_candidate(self, edit):
        index = self.selected
        return self.edits[:index] + (edit,) + self.edits[index + 1:]

    def undo(self):
        if self.pending:
            self.pending.pop()
            if not self.pending:
                self.wall = None
        elif self.previous:
            self.edits, self.selected = self.previous.pop()

    def place(self, xy):
        wall, station = self.track.snap(xy)
        if self.edit:
            raise ValueError('Choose Add deformation before placing a new section.')
        if self.pending and wall != self.wall:
            raise ValueError('A, B and P must be on the same track wall.')
        if len(self.pending) == 1:
            self.track.arc(wall, self.pending[0], station)
        if len(self.pending) == 2:
            a, b = self.pending
            edge, sign, span = self.track.arc(wall, a, b)
            peak = (sign * (station - a)) % edge.length
            if not 4 * self.track.step <= peak <= span - 4 * self.track.step:
                raise ValueError('Click P inside the highlighted arc, away from the endpoints.')
            self.change(Deformation(uuid4().hex, wall, a, station, b, 'inward', .10))
        else:
            self.wall = wall
            self.pending.append(station)


def show(track, edits, output_root):
    import matplotlib.pyplot as plt
    from matplotlib.widgets import Button, RadioButtons, Slider, TextBox

    editor = Editor(track, edits or ())
    figure = plt.figure(figsize=(13, 8))
    map_axis = figure.add_axes((.07, .19, .62, .72))
    figure.suptitle('IFAC track-boundary deformation', fontsize=16)
    status = figure.text(.07, .09, '', fontsize=10, va='top', wrap=True)
    figure.text(.72, .91, 'Deformation settings', fontsize=13, weight='bold')
    figure.text(.72, .865, 'Click a D marker or use Previous / Next.\nWheel zoom · Toolbar pan · Drag A, B or P',
                fontsize=9, va='top')

    def textbox(label, y):
        box = TextBox(figure.add_axes((.81, y, .15, .043)), label)
        box.label.set_fontsize(9)
        return box

    inputs = [textbox(label, y) for label, y in zip(('A [m] ', 'P [m] ', 'B [m] ', 'Offset [m] '),
                                                    (.78, .73, .68, .63))]
    figure.text(.73, .605, 'P along arc (A = 0%, B = 100%)', fontsize=9)
    position = Slider(figure.add_axes((.73, .567, .175, .025)), '', 0, 100,
                      valinit=0, valfmt='%.1f%%')
    figure.text(.73, .542, 'Offset [m] · 0 to 0.30', fontsize=9)
    magnitude = Slider(figure.add_axes((.73, .504, .175, .025)), '', 0, .30,
                       valinit=0, valfmt='%.3f')
    direction = RadioButtons(figure.add_axes((.73, .375, .23, .11)), ('inward', 'outward'))
    buttons = {}

    def button(label, y, action):
        widget = Button(figure.add_axes((.73, y, .23, .045)), label)
        widget.on_clicked(action)
        buttons[label] = widget

    def set_silently(widget, value):
        events = widget.eventson
        widget.eventson = False
        try:
            widget.set_val(value)
        finally:
            widget.eventson = events

    def current_arc():
        return track.arc(editor.edit.boundary, float(inputs[0].text), float(inputs[2].text))

    def sync_sliders(_=None):
        if not editor.edit:
            for slider in (position, magnitude):
                slider.set_active(False)
                set_silently(slider, 0)
            return
        try:
            edge, sign, span = current_arc()
        except ValueError:
            position.set_active(False)
            position.valtext.set_text('—')
        else:
            position.set_active(True)
            try:
                peak = float(inputs[1].text)
                progress = ((peak - float(inputs[0].text)) * sign) % edge.length
                if 0 <= peak < edge.length and progress <= span + 1e-8:
                    set_silently(position, min(100., 100 * progress / span))
                else:
                    position.valtext.set_text('—')
            except ValueError:
                position.valtext.set_text('—')
        magnitude.set_active(True)
        try:
            offset = float(inputs[3].text)
            if not np.isfinite(offset) or offset < 0:
                raise ValueError
            set_silently(magnitude, min(offset, magnitude.valmax))
            if offset > magnitude.valmax:
                magnitude.valtext.set_text('>0.30')
        except ValueError:
            magnitude.valtext.set_text('—')
        figure.canvas.draw_idle()

    def move_position(percent):
        if editor.edit:
            edge, sign, span = current_arc()
            station = float(inputs[0].text) + sign * span * percent / 100
            inputs[1].set_val(format(station % edge.length, '.12g'))
            show_slider_preview()

    def move_magnitude(offset):
        inputs[3].set_val(format(offset, '.6g'))
        show_slider_preview()

    for field in inputs:
        field.on_text_change(sync_sliders)

    def sync():
        fields = editor.edit
        values = (fields.a_m, fields.p_m, fields.b_m, fields.displacement_m) if fields else ('',) * 4
        for field, value in zip(inputs, values):
            set_silently(field, format(value, '.12g') if fields else value)
        sync_sliders()
        direction.set_active(1 if fields and fields.direction == 'outward' else 0)

    slider_pending = False
    draft_wall = draft_peak = None

    def refresh(message='', checked=None):
        nonlocal draft_wall, draft_peak
        draft_wall = draft_peak = None
        limits = (map_axis.get_xlim(), map_axis.get_ylim()) if map_axis.has_data() else None
        map_axis.clear()
        selected = editor.edit
        preview = None
        error = ''
        if editor.edits:
            try:
                preview = checked if checked is not None else track.compose(editor.edits)
                error = ' '.join(preview.errors)
            except ValueError as exc:
                error = str(exc)
        draw_map(map_axis, track, preview, selected=editor.selected)
        for index, item in enumerate(editor.edits):
            xy = track.boundaries[item.boundary].at(item.p_m)
            map_axis.annotate(f'D{index + 1}', xy, xytext=(9, -17), textcoords='offset points',
                              bbox=dict(facecolor='gold' if index == editor.selected else 'white', pad=2),
                              zorder=8, gid=f'deformation-{index}')
        selector.set_text(f'D{editor.selected + 1} of {len(editor.edits)} · {selected.boundary} wall'
                          if selected else f'{len(editor.edits)} saved · Adding section')
        buttons['Remove deformation'].set_active(selected is not None)

        if selected:
            mark_anchors(map_axis, track, selected.boundary, [selected.a_m, selected.b_m, selected.p_m])
            edge = track.boundaries[selected.boundary]
            map_axis.set_title(f'Selected {selected.boundary} wall · {selected.id[:8]} · {edge.length:.2f} m loop')

        else:
            if len(editor.pending) == 2:
                edge, sign, span = track.arc(editor.wall, *editor.pending)
                arc = edge.at(editor.pending[0] + sign * np.linspace(0, span, 300))
                map_axis.plot(*arc.T, color='gold', lw=2, label='Selected arc')
            mark_anchors(map_axis, track, editor.wall, editor.pending)
            map_axis.set_title('Click ' + ('A · section start', 'B · section end', 'P · peak displacement')[len(editor.pending)])
        if preview and not error:
            minima = preview.checks['minimum_clearance_m']
            error = f'Validation passed · Raceline clearance {minima["raceline"]:.3f} m'
        if limits:
            map_axis.set_xlim(*limits[0])
            map_axis.set_ylim(*limits[1])
        map_axis.legend(loc='upper right', fontsize=8)
        status.set_text('\n'.join(fill(part, width=106) for part in (message, error) if part))
        export = buttons['Export validated map']
        export.set_active(bool(preview and not preview.errors))
        export.ax.set_facecolor('#c7eacf' if export.active else '#ececec')
        figure.canvas.draw_idle()

    def input_candidate():
        a, p, b, offset = [float(field.text) for field in inputs]
        return replace(editor.edit, a_m=a, p_m=p, b_m=b,
                       direction=direction.value_selected, displacement_m=offset)

    def show_slider_preview():
        nonlocal slider_pending, draft_wall, draft_peak
        if editor.edit is None:
            return
        slider_pending = True
        buttons['Export validated map'].set_active(False)
        buttons['Export validated map'].ax.set_facecolor('#ececec')
        if draft_wall is None:
            for line in map_axis.lines:
                if line.get_label() == 'Edited wall' or line.get_gid() == 'anchor-P':
                    line.set_visible(False)
            for annotation in map_axis.texts:
                if annotation.get_text() == 'P':
                    annotation.set_visible(False)
            draft_wall, = map_axis.plot([], [], color='#42e395', lw=2, scalex=False, scaley=False)
            draft_peak, = map_axis.plot([], [], 'o', color='#42e395', zorder=7,
                                        scalex=False, scaley=False)
        try:
            candidate = input_candidate()
            edge, _, _, _, changed = track.deformation_section(candidate)
            draft_wall.set_data(*changed.T)
            x, y = edge.at(candidate.p_m)
            draft_peak.set_data([x], [y])
            status.set_text('Draft outline · Release the slider to update occupancy and validate.')
        except ValueError as exc:
            draft_wall.set_data([], [])
            draft_peak.set_data([], [])
            status.set_text(fill(str(exc), width=106))
        figure.canvas.draw_idle()

    position.on_changed(move_position)
    magnitude.on_changed(move_magnitude)

    def apply(_):
        nonlocal slider_pending
        slider_pending = False
        if not editor.edit:
            refresh('Select A, B and P on the map first.')
            return
        try:
            candidate = input_candidate()
            # Structural errors leave the last edit intact. Raster/clearance
            # failures can be previewed, with export disabled.
            checked = track.compose(editor.with_candidate(candidate))
            editor.change(candidate)
            refresh(checked=checked)
        except ValueError as exc:
            sync()
            refresh(str(exc))

    def undo(_):
        editor.undo()
        sync()
        refresh('Undid last change.')

    def remove(_):
        editor.change(None)
        sync()
        refresh('Deformation removed. Undo restores it.')

    def export(_):
        try:
            stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S%fZ')
            session = export_session(track, editor.edits, output_root / f'ifac_{stamp}', save_preview)
            print(f'Exported {session}', flush=True)
            refresh(f'Exported {session.parent.name} · session.yaml and map pair')
        except (ValueError, OSError) as exc:
            refresh(str(exc))

    def select(index):
        editor.select(index)
        sync()
        refresh()

    def browse(step):
        if editor.edits:
            index = editor.selected if editor.selected is not None else (-1 if step > 0 else 0)
            select((index + step) % len(editor.edits))
            edit = editor.edit
            x, y = track.boundaries[edit.boundary].at(edit.p_m)
            xmin, xmax = map_axis.get_xlim()
            ymin, ymax = map_axis.get_ylim()
            if not (xmin <= x <= xmax and ymin <= y <= ymax):
                map_axis.set_xlim(x - (xmax - xmin) / 2, x + (xmax - xmin) / 2)
                map_axis.set_ylim(y - (ymax - ymin) / 2, y + (ymax - ymin) / 2)
                figure.canvas.draw_idle()

    selector = figure.text(.73, .106, '', fontsize=10)
    button('Add deformation', .335, lambda _: select(None))
    button('Apply numeric settings', .285, apply)

    button('Undo edit or click', .235, undo)
    button('Remove deformation', .185, remove)
    button('Export validated map', .135, export)

    navigation = [
        Button(figure.add_axes((x, .046, .11, .047)), label)
        for x, label in ((.73, 'Previous'), (.85, 'Next'))
    ]
    navigation[0].on_clicked(lambda _: browse(-1))
    navigation[1].on_clicked(lambda _: browse(1))

    drag = None

    def press(event):
        nonlocal drag
        if event.inaxes != map_axis or event.button != 1 or getattr(figure.canvas.toolbar, 'mode', ''):
            return
        for label in map_axis.texts:
            gid = label.get_gid() or ''
            if gid.startswith('deformation-') and label.contains(event)[0]:
                select(int(gid.split('-')[1]))
                return
        point = np.array([event.xdata, event.ydata])
        if editor.edit:
            selected = editor.edit
            edge = track.boundaries[selected.boundary]
            handle = map_axis.transData.transform(edge.at([selected.a_m, selected.p_m, selected.b_m]))
            distance = np.linalg.norm(handle - [event.x, event.y], axis=1)
            if np.min(distance) <= 12:
                drag = int(np.argmin(distance))
            return
        try:
            editor.place(point)
            sync()
            refresh()
        except ValueError as exc:
            refresh(str(exc))

    def release(event):
        nonlocal drag
        if slider_pending and event.button == 1:
            apply(None)
            return
        if drag is None:
            return
        index, drag = drag, None
        if event.inaxes != map_axis:
            return
        try:
            name, station = track.snap([event.xdata, event.ydata])
            if name != editor.edit.boundary:
                raise ValueError('Handles must stay on the selected track wall.')
            inputs[index].set_val(format(station, '.9g'))
            apply(None)
        except ValueError as exc:
            refresh(str(exc))

    figure.canvas.mpl_connect('button_press_event', press)
    figure.canvas.mpl_connect('button_release_event', release)
    figure.canvas.mpl_connect('scroll_event', lambda event: zoom_at_cursor(map_axis, event))
    sync()
    refresh('Saved deformation selected for editing.' if edits else 'Click the original purple wall to begin.')
    plt.show()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group()
    source.add_argument('--original-map', type=Path, help='Start a new session from the original IFAC YAML')
    source.add_argument('--deformed-map', type=Path, help='Edit an exported deformed_map.yaml and its sibling session')
    source.add_argument('--open-session', type=Path, help='Reopen an exported session.yaml')
    source.add_argument('--generate-ifac-example', type=Path, metavar='NEW_DIRECTORY',
                        help='Export the fixed 1 m IFAC experiment without opening a window')
    parser.add_argument('--regenerate', type=Path, metavar='NEW_DIRECTORY',
                        help='Revalidate and export a saved session without a window')
    args = parser.parse_args()
    if args.regenerate and not (args.open_session or args.deformed_map):
        parser.error('--regenerate requires --open-session or --deformed-map')
    try:
        if args.deformed_map:
            if args.deformed_map.name != 'deformed_map.yaml' or not args.deformed_map.is_file():
                raise ValueError('Select an exported deformed_map.yaml with its sibling session.yaml.')
            track, edits = open_session(args.deformed_map.with_name('session.yaml'))
        elif args.open_session:
            track, edits = open_session(args.open_session)
        else:
            original = args.original_map or ORIGINAL_MAP
            if original.resolve() != ORIGINAL_MAP.resolve():
                raise ValueError(f'This editor uses the original IFAC map at {ORIGINAL_MAP}. Use --deformed-map for an export.')
            track = TrackMap(original, IFAC / 'centerline_points_smooth.csv', IFAC / 'raceline_points_optimized.csv')
            edits = ()
        if args.generate_ifac_example:
            edits = (Deformation('ifac_outer_inward_1m_v1', 'outer', 15.5, 16., 16.5, 'inward', .10),)
            print(export_session(track, edits, args.generate_ifac_example, save_preview))
            return
        if args.regenerate:
            print(export_session(track, edits, args.regenerate, save_preview))
        else:
            import matplotlib.pyplot as plt
            if plt.get_backend().lower() == 'agg':
                raise ValueError('An interactive display is required. Use --regenerate for headless export.')
            show(track, edits, OUTPUT)
    except (OSError, ValueError, KeyError, TypeError, yaml.YAMLError) as exc:
        parser.exit(1, f'Workbench error: {exc}\n')


if __name__ == '__main__':
    main()
