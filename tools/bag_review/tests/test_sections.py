"""Selection is enforced before decoding and retained across the report lifecycle."""
import unittest
from pathlib import Path
from unittest.mock import patch

from tools.bag_review import analysis, archive, sections
from tools.bag_review.model import Report


class SelectionTest(unittest.TestCase):
    def test_invalid_and_empty_do_not_fall_back_to_full(self):
        self.assertEqual(sections.normalize(None), sections.ALL)
        for bad in [[], '', [''], 'velocity', ['x'], {'lambda': True}, [1], [['position']]]:
            with self.subTest(value=bad), self.assertRaises(ValueError):
                sections.normalize(bad)

    def test_selection_order_does_not_fragment_cache(self):
        def key(ids):
            return archive.prepare({}, path=Path('test.bag'), sha='abc', sections=ids).cache_key('demo')
        self.assertEqual(key(None), key(list(reversed(sections.ALL))))
        self.assertEqual(key(['velocity', 'lambda']), key(['lambda', 'velocity', 'lambda']))
        self.assertEqual(len({key(None), key(['lambda']), key(['velocity'])}), 3)

    def test_no_implicit_ulog_car_or_mission_processing_for_lambda(self):
        doc = dict(status='paired', pairing={'ulog':'paired.ulg'}, files=[
            {'name': name, 'sha256':'abc'} for name in
            ('paired.ulg','car_m65.bag','car_m65_meta.json','goal_1.json')],
            car_pairing=dict(method='test', name='car_m65.bag'))
        entry = archive.Entry('test', Path('.'), doc, Path('never-open.bag'), 'abc', 'demo')
        with patch.object(archive.Inputs, 'check', side_effect=AssertionError):
            data = archive.prepare({'test':entry}, path=entry.bag, sha='abc', sections=['lambda'])
        self.assertEqual(data.extras, {})
        with patch.object(analysis, 'read_bag', return_value={}) as read, \
                patch('tools.bag_review.control.analyze') as control, \
                patch('tools.bag_review.tether.analyze') as tether:
            r = analysis.analyze(data)
        self.assertEqual(read.call_count, 1)
        self.assertEqual(read.call_args.args[1], {'/fastlio/degeneracy', '/Odometry', '/tf_static',
                                                 '/mavros/state', '/mavros/extended_state'})
        control.assert_not_called()
        tether.assert_not_called()
        self.assertEqual(r.meta['sections'], ['lambda'])
        self.assertTrue(any('没有可用数据' in text for text in r.warnings))

    def test_internal_dependencies_do_not_leak_into_export(self):
        r = Report()
        for key in ('nav.x', 'lio.pose1', 'lio.x', 'lio.y'):
            r.add(key, [0], [1], key)
        r.plot('FAST-LIO 退化', '轨迹', [['lio.x', 'lio.y']], kind='xy', colors=['lio.pose1'])
        r.plot('导航跟踪', '位置', ['nav.x'])
        r.metric('导航跟踪', '导航', 1)
        sections.restrict(r, ('lambda',))
        self.assertEqual(set(r.series), {'lio.x', 'lio.y', 'lio.pose1'})
        self.assertEqual(set(r.info), set(r.series))
        self.assertEqual(len(r.charts), 1)
        self.assertFalse(r.metrics)
