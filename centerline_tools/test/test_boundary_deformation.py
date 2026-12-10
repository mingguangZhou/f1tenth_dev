from dataclasses import replace
from pathlib import Path
import sys

import cv2
import numpy as np
import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from boundary_deformation_workbench import Editor, IFAC, HERE, save_preview, show
from centerline_tools.boundary_deformation import (
    Deformation, TrackMap, export_session, open_session, tapered_offsets,
)


@pytest.fixture(scope='module')
def track():
    return TrackMap(HERE.parent / 'f1tenth_gym_ros/maps/ifac_roboracer.yaml',
                    IFAC / 'centerline_points_smooth.csv', IFAC / 'raceline_points_optimized.csv')


@pytest.mark.parametrize('wall,start,direction', [
    ('outer', 15., 'outward'), ('outer', 15., 'inward'),
    ('inner', 27., 'outward'), ('inner', 27., 'inward'),
])
def test_ifac_raster_and_clearance(track, wall, start, direction):
    edit = Deformation('fixture', wall, start, start + 1, start + 2, direction, .15)
    p = track.preview(edit)
    assert not p.errors
    np.testing.assert_array_equal(p.section[[0, -1]], p.changed_section[[0, -1]])
    assert np.max(np.linalg.norm(p.changed_section - p.section, axis=1)) == pytest.approx(.15)
    assert np.any(p.removed) == (direction == 'inward')
    assert np.any(p.added) == (direction == 'outward')
    np.testing.assert_array_equal(track.image[~(p.added | p.removed)], p.image[~(p.added | p.removed)])
    assert abs(abs(p.checks['peak_raster_displacement_signed_m']) - .15) <= 2 * track.step
    assert min(p.checks['minimum_clearance_m'].values()) >= .25


def test_taper_and_seam(track):
    np.testing.assert_allclose(tapered_offsets(np.array([0., .5, 1., 2., 3.]), 1., 3.),
                               [0., .5, 1., .5, 0.])
    edge = track.boundaries['outer']
    _, sign, span = track.arc('outer', edge.length - 1., 2.)
    assert (sign, span) == pytest.approx((1, 3.))
    _, sign, span = track.arc('outer', 2., edge.length - 1.)
    assert (sign, span) == pytest.approx((-1, 3.))


def test_editor_ambiguous_invalid_and_undo(track):
    edge = track.boundaries['outer']
    with pytest.raises(ValueError, match='equally long'):
        track.arc('outer', 0., edge.length / 2)
    with pytest.raises(ValueError, match='within 0.50'):
        track.snap([-100., -100.])
    with pytest.raises(ValueError, match='P must lie'):
        track.preview(Deformation('bad', 'outer', 15., 18., 17., 'inward', .15))
    editor = Editor(track)
    editor.place(edge.at(15.))
    with pytest.raises(ValueError, match='same track wall'):
        editor.place(track.boundaries['inner'].at(15.))
    for station in (17., 16.):
        editor.place(edge.at(station))
    original = editor.edit
    assert original.p_m == pytest.approx(16.)
    editor.change(replace(original, displacement_m=.15))
    editor.undo()
    assert editor.edit == original
    editor.change(None)
    editor.undo()
    assert editor.edit == original


def test_reject_large_or_insufficient_clearance(track, tmp_path):
    with pytest.raises(ValueError, match='outside|leaves|crosses'):
        track.preview(Deformation('bad', 'outer', 15., 16., 17., 'outward', 20.))
    tight = TrackMap(*(track.source[k]['path'] for k in ('map_yaml', 'centerline', 'raceline')),
                     clearance_m=.40)
    with pytest.raises(ValueError, match='Raceline clearance'):
        export_session(tight, (Deformation('bad', 'outer', 15., 16., 17., 'inward', .15),),
                       tmp_path / 'rejected', save_preview)
    assert not (tmp_path / 'rejected').exists()


def test_session_reopens_regenerates_and_edits(track, tmp_path):
    edit = Deformation('fixture', 'outer', 15., 16., 17., 'inward', .15)
    second = Deformation('fixture-2', 'inner', 27., 28., 29., 'outward', .15)
    path = export_session(track, (edit, second), tmp_path / 'one', save_preview)
    loaded, selected = open_session(path)
    assert selected == (edit, second)
    repeat = export_session(loaded, selected, tmp_path / 'two', save_preview)
    for name in ('deformed_map.png', 'deformed_map.yaml', 'preview.png', 'session.yaml'):
        assert (path.parent / name).read_bytes() == (repeat.parent / name).read_bytes()
    meta = yaml.safe_load((path.parent / 'deformed_map.yaml').read_text())
    assert meta == dict(track.raw, image='deformed_map.png')
    raster = cv2.imread(str(path.parent / meta['image']), cv2.IMREAD_UNCHANGED)
    np.testing.assert_array_equal(raster, np.flipud(track.compose(selected).image))
    modified = export_session(loaded, (replace(edit, p_m=16.2), second), tmp_path / 'three', save_preview)
    _, revised = open_session(modified)
    assert revised == (replace(edit, p_m=16.2), second)
    with pytest.raises(FileExistsError):
        export_session(track, selected, path.parent, save_preview)
    data = yaml.safe_load(path.read_text())
    data['source']['map_image']['sha256'] = 'mismatch'
    path.write_text(yaml.safe_dump(data))
    with pytest.raises(ValueError, match='hashes'):
        open_session(path)


def test_gui_mouse_workflow(track, tmp_path, monkeypatch):
    import matplotlib.pyplot as plt
    from matplotlib.backend_bases import MouseEvent
    import matplotlib.widgets as widgets

    fields = []
    original_textbox = widgets.TextBox

    def remember_textbox(*args, **kwargs):
        field = original_textbox(*args, **kwargs)
        fields.append(field)
        return field

    monkeypatch.setattr(widgets, 'TextBox', remember_textbox)

    def exercise():
        figure = plt.gcf()
        canvas = figure.canvas
        axis = figure.axes[0]
        edge = track.boundaries['outer']

        def emit(event, xy, button=1):
            canvas.callbacks.process(event, MouseEvent(event, canvas, *axis.transData.transform(xy), button=button))

        for station in (15., 17., 16.):
            for event in ('button_press_event', 'button_release_event'):
                emit(event, edge.at(station))
        assert 'Validation passed' in figure.texts[1].get_text()
        emit('scroll_event', edge.at(16.), button='up')
        emit('button_press_event', edge.at(16.))
        emit('button_release_event', edge.at(16.25))
        assert float(fields[1].text) == pytest.approx(16.25, abs=.08)

        def click(target, fraction=.5):
            point = target.transAxes.transform((fraction, .5))
            for event in ('button_press_event', 'button_release_event'):
                canvas.callbacks.process(event, MouseEvent(event, canvas, *point, button=1))

        position, magnitude = [ax for ax in figure.axes if ax.get_xlim() in [(0., 100.), (0., .3)]]
        point = position.transAxes.transform((.75, .5))
        canvas.callbacks.process('button_press_event', MouseEvent('button_press_event', canvas, *point, button=1))
        assert 'Draft outline' in figure.texts[1].get_text()
        assert len(axis.lines[-2].get_xdata()) > 2
        canvas.callbacks.process('button_release_event', MouseEvent('button_release_event', canvas, *point, button=1))
        assert 'Validation passed' in figure.texts[1].get_text()
        click(magnitude, .5)
        assert 'Validation passed' in figure.texts[1].get_text()
        assert float(fields[1].text) == pytest.approx(16.5)
        assert float(fields[3].text) == pytest.approx(.15)
        fields[1].set_val('15.5')
        fields[3].set_val('0.12')
        assert '25.0%' in [label.get_text() for label in position.texts]
        assert '0.120' in [label.get_text() for label in magnitude.texts]
        def action(label):
            click(next(ax for ax in figure.axes if any(t.get_text() == label for t in ax.texts)))

        action('Apply numeric settings')
        action('Add deformation')
        for station in (21., 23., 22.):
            for event in ('button_press_event', 'button_release_event'):
                emit(event, edge.at(station))
        assert float(fields[1].text) == pytest.approx(22., abs=.08)
        action('Previous')
        assert float(fields[1].text) == pytest.approx(15.5)
        action('Next')
        assert float(fields[1].text) == pytest.approx(22., abs=.08)
        action('Export validated map')
        plt.close(figure)

    monkeypatch.setattr(plt, 'show', exercise)
    show(track, None, tmp_path)
    _, (edit, second) = open_session(next(tmp_path.glob('*/session.yaml')))
    assert edit.p_m == pytest.approx(15.5)
    assert edit.displacement_m == pytest.approx(.12)
    assert second.p_m == pytest.approx(22., abs=.08)


def test_composition_rejects_overlap_and_preserves_nonoverlapping_edits(track):
    first = Deformation('first', 'outer', 15., 16., 17., 'inward', .15)
    second = Deformation('second', 'outer', 21., 22., 23., 'outward', .15)
    composed = track.compose((first, second))
    assert not composed.errors
    np.testing.assert_array_equal(composed.image, track.compose((second, first)).image)
    assert composed.added.any() and composed.removed.any()
    overlap = replace(second, a_m=16., p_m=17., b_m=18.)
    assert any('overlaps' in error for error in track.compose((first, overlap)).errors)
    editor = Editor(track, (first, second))
    editor.select(1)
    editor.change(replace(second, displacement_m=.12))
    assert editor.edits[0] == first
    editor.change(None)
    editor.undo()
    assert editor.edit.id == second.id and editor.edit.displacement_m == .12
