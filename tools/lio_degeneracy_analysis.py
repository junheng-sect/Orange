#!/usr/bin/env python3
"""Inspect FAST-LIO geometry diagnostics in ROS 1 bags without a ROS installation."""

import argparse
import csv
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from rosbags.highlevel import AnyReader, AnyReaderError

DIAGNOSTIC = '/fastlio/degeneracy'
ODOM = '/Odometry'
SPECTRA = {'pose': 6, 'trans': 3, 'rot': 3, 'schur_trans': 3, 'schur_rot': 3}
METRICS = ('pose', 'trans', 'rot', 'schur_trans', 'schur_rot', 'trans_ratio')
TITLES = ('A', 'Aₜₜ', 'Aᵣᵣ', 'Sₜₜ', 'Sᵣᵣ', 'λmin(Aₜₜ) / m')
QUANTILES = (0, 1, 5, 10, 50, 90, 100)
QUANTILE_NAMES = ('min', 'p1', 'p5', 'p10', 'p50', 'p90', 'max')
UPPER = np.triu_indices(6)
COLORS = ('#0072B2', '#D55E00', '#009E73', '#CC79A7', '#E69F00', '#373737')


def check_input(topics):
    if DIAGNOSTIC in topics:
        return 'diagnostic'
    if {'/livox/lidar', '/livox/imu'} <= set(topics):
        return 'raw'
    return 'unsupported'


def reconstruct_hth(upper):
    matrix = np.empty((6, 6), dtype=float)
    matrix[UPPER] = upper
    matrix[UPPER[1], UPPER[0]] = upper
    return matrix


def schur_spectra(matrix, rcond=1e-12):
    tt, tr, rr = matrix[:3, :3], matrix[:3, 3:], matrix[3:, 3:]
    trans = tt - tr @ np.linalg.pinv(rr, rcond=rcond, hermitian=True) @ tr.T
    rot = rr - tr.T @ np.linalg.pinv(tt, rcond=rcond, hermitian=True) @ tr
    scale = max(1.0, np.max(np.abs(matrix)))
    result = []
    for block in (trans, rot):
        values = np.linalg.eigvalsh((block + block.T) * 0.5)
        if values[0] < -1e-9 * scale:
            raise ValueError('Schur complement has a materially negative eigenvalue')
        result.append(values.clip(min=0))
    return result


def low_intervals(times, flag):
    """Return inclusive index bounds, closing a run at invalid scans and timestamp gaps."""
    times, flag = np.asarray(times), np.asarray(flag, dtype=bool)
    steps = np.diff(times)
    positive = steps[steps > 0]
    gap = 3 * np.median(positive) if len(positive) else np.inf
    intervals = []
    start = None
    for index, low in enumerate(flag):
        if start is not None and (not low or times[index] - times[index - 1] > gap):
            intervals.append((start, index - 1))
            start = None
        if low and start is None:
            start = index
    if start is not None:
        intervals.append((start, len(times) - 1))
    return intervals


def stamp_ns(message):
    return message.header.stamp.sec * 10**9 + message.header.stamp.nanosec


def vec3(vector):
    return np.array([vector.x, vector.y, vector.z])


@dataclass
class Flight:
    name: str
    group: str
    stamps: np.ndarray
    time: np.ndarray
    valid: np.ndarray
    position: np.ndarray
    trans_axis: np.ndarray
    rot_axis_body: np.ndarray
    rot_axis_world: np.ndarray
    values: dict
    flags: dict
    meta: dict


def read_flight(path, name, group, args):
    diagnostics, odometry = {}, {}
    with AnyReader([path]) as bag:
        kind = check_input(bag.topics)
        if kind == 'raw':
            raise ValueError(f'{path}: 原始包，请先运行 scripts/replay_fastlio_degeneracy.py')
        if kind != 'diagnostic':
            raise ValueError(f'{path}: 缺少 {DIAGNOSTIC}，也没有可回放的 Livox 雷达与 IMU')
        for connection, _, raw in bag.messages(connections=[
                c for c in bag.connections if c.topic in (DIAGNOSTIC, ODOM)]):
            if connection.topic == DIAGNOSTIC and connection.msgtype != 'fast_lio/msg/DegeneracyStatus':
                raise ValueError(f'{path}: 意外的诊断类型 {connection.msgtype}')
            msg = bag.deserialize(raw, connection.msgtype)
            stamp = stamp_ns(msg)
            target = diagnostics if connection.topic == DIAGNOSTIC else odometry
            if stamp in target:
                raise ValueError(f'{path}: {connection.topic} 的 header.stamp 重复 ({stamp})')
            target[stamp] = msg
    if not diagnostics:
        raise ValueError(f'{path}: 诊断话题为空')

    stamps = np.array(sorted(diagnostics), dtype=np.int64)
    messages = [diagnostics[stamp] for stamp in stamps]
    time = (stamps - stamps[0]) / 1e9
    valid = np.array([msg.valid for msg in messages])
    values = {name: np.full((len(stamps), count), np.nan) for name, count in SPECTRA.items()}
    values['trans_ratio'] = np.full((len(stamps), 1), np.nan)
    position = np.full((len(stamps), 3), np.nan)
    trans_axis, rot_body, rot_world = position.copy(), position.copy(), position.copy()
    pose_axis = np.full((len(stamps), 6), np.nan)
    upper = np.full((len(stamps), 21), np.nan)
    thresholds = np.array([
        [msg.eig_threshold_trans if args.trans_threshold is None else args.trans_threshold,
         msg.eig_threshold_rot if args.rot_threshold is None else args.rot_threshold]
        for msg in messages
    ])
    for i, (stamp, msg) in enumerate(zip(stamps, messages)):
        odom = odometry.get(stamp)
        if odom is not None and odom.header.frame_id == msg.header.frame_id:
            position[i] = vec3(odom.pose.pose.position)
        if not msg.valid:
            continue
        for key in ('pose', 'trans', 'rot'):
            values[key][i] = getattr(msg, 'eig_' + key)
        values['trans_ratio'][i, 0] = msg.min_eig_trans_ratio
        trans_axis[i] = vec3(msg.degen_dir_trans)
        rot_body[i] = vec3(msg.degen_dir_rot)
        pose_axis[i] = msg.degen_vec_pose
        upper[i] = msg.hth_upper
        values['schur_trans'][i], values['schur_rot'][i] = schur_spectra(reconstruct_hth(upper[i]))
        if np.isfinite(position[i]).all() and odom.child_frame_id == 'body':
            q = odom.pose.pose.orientation
            norm = np.linalg.norm([q.x, q.y, q.z, q.w])
            if np.isfinite(norm) and norm > 0:
                xyz, w = vec3(q) / norm, q.w / norm
                rot_world[i] = rot_body[i] + 2 * np.cross(xyz, np.cross(xyz, rot_body[i]) + w * rot_body[i])

    flags = {
        'trans': valid & (values['trans'][:, 0] < thresholds[:, 0]),
        'rot': valid & (values['rot'][:, 0] < thresholds[:, 1]),
    }
    flags['any'] = flags['trans'] | flags['rot']
    meta = {
        'downsampled_points': [msg.downsampled_points for msg in messages],
        'effct_feat_num': [msg.effct_feat_num for msg in messages],
        'eskf_iterations': [msg.eskf_iterations for msg in messages],
        'res_mean': [msg.res_mean if msg.valid else np.nan for msg in messages],
        'cond_pose': [msg.cond_pose if msg.valid else np.nan for msg in messages],
        'cond_trans': [msg.cond_trans if msg.valid else np.nan for msg in messages],
        'cond_rot': [msg.cond_rot if msg.valid else np.nan for msg in messages],
        'threshold_trans': thresholds[:, 0], 'threshold_rot': thresholds[:, 1],
        **{f'degenerate_{key}': flag for key, flag in flags.items()},
    }
    for i in range(len(UPPER[0])):
        meta[f'hth_{UPPER[0][i]}{UPPER[1][i]}'] = upper[:, i]
    for i in range(6):
        meta[f'pose_axis_{i}'] = pose_axis[:, i]
    return Flight(name, group, stamps, time, valid, position, trans_axis, rot_body, rot_world,
                  values, flags, meta)


def write_columns(path, columns):
    with path.open('w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(columns)
        writer.writerows(zip(*columns.values()))


def write_frames(flight, out, variance):
    columns = {'stamp_ns': flight.stamps, 'elapsed_s': flight.time, 'valid': flight.valid,
               **flight.meta}
    for prefix, points in (('position', flight.position), ('trans_axis', flight.trans_axis),
                           ('rot_axis_body', flight.rot_axis_body)):
        columns.update({f'{prefix}_{axis}': points[:, i] for i, axis in enumerate('xyz')})
    for key, array in flight.values.items():
        for index, series in enumerate(array.T):
            columns[f'{key}_{index}'] = series
            if variance is not None and key in SPECTRA:
                columns[f'{key}_{index}_weighted'] = series / variance
    write_columns(out / 'frames.csv', columns)

    with (out / 'intervals.csv').open('w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(['flag', 'start_stamp_ns', 'end_stamp_ns', 'start_s', 'end_s',
                         'observed_span_s', 'scans'])
        for key, flag in flight.flags.items():
            for start, end in low_intervals(flight.time, flag):
                writer.writerow([key, flight.stamps[start], flight.stamps[end], flight.time[start],
                                 flight.time[end], flight.time[end] - flight.time[start], end - start + 1])


def write_summary(flights, out):
    with (out / 'quantiles.csv').open('w', newline='') as stats, (
            out / 'coverage.csv').open('w', newline='') as coverage:
        writer, counts = csv.writer(stats), csv.writer(coverage)
        writer.writerow(['bag', 'group', 'metric', 'eigen_index', 'n', *QUANTILE_NAMES])
        counts.writerow(['bag', 'group', 'diagnostic_frames', 'valid_frames', 'matched_odometry',
                         'trans_below', 'rot_below', 'either_below'])
        for flight in flights:
            n_valid = np.count_nonzero(flight.valid)
            matched = np.count_nonzero(np.isfinite(flight.position).all(axis=1))
            low_counts = [np.count_nonzero(mask) for mask in flight.flags.values()]
            counts.writerow([flight.name, flight.group, len(flight.time), n_valid, matched, *low_counts])
            print(f'\n{flight.name} [{flight.group or "未分组"}] '
                  f'有效 {n_valid}/{len(flight.time)}，对齐里程计 {matched}，低于阈值 {low_counts}')
            print('metric             ' + ' '.join(f'{key:>10}' for key in QUANTILE_NAMES))
            for key, data in flight.values.items():
                for index, series in enumerate(data.T):
                    series = series[np.isfinite(series)]
                    quantiles = np.percentile(series, QUANTILES) if len(series) else [np.nan] * len(QUANTILES)
                    writer.writerow([flight.name, flight.group, key, index, len(series), *quantiles])
                    print(f'{key}[{index}]'.ljust(19) + ' '.join(f'{value:10.4g}' for value in quantiles))


def figure_modules():
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    import plotly.graph_objects as go
    from plotly.subplots import make_subplots
    plt.rcParams.update({'axes.spines.top': False, 'axes.spines.right': False, 'font.size': 9})
    return plt, go, make_subplots


def save_png(fig, path):
    fig.savefig(path, dpi=180)
    return path


def plot_single(flight, out, embed_js):
    plt, go, subplots = figure_modules()
    from matplotlib.colors import FuncNorm

    fig, axes = plt.subplots(3, 2, figsize=(12, 8), sharex=True, layout='constrained')
    timeline = subplots(rows=3, cols=2, shared_xaxes='all', subplot_titles=TITLES,
                        vertical_spacing=0.08)
    for i, (key, title, ax) in enumerate(zip(METRICS, TITLES, axes.flat)):
        row, col = i // 2 + 1, i % 2 + 1
        threshold = flight.meta.get('threshold_' + key)
        if threshold is not None:
            ax.plot(flight.time, threshold, '--', lw=0.8, color='#777777')
            timeline.add_trace(go.Scatter(x=flight.time, y=threshold, mode='lines',
                                         line={'color': '#777777', 'dash': 'dot'},
                                         name='Threshold', showlegend=i == 1), row=row, col=col)
        for index, values in enumerate(flight.values[key].T):
            label = f'λ{index}' if key != 'trans_ratio' else 'Ratio'
            ax.plot(flight.time, values, color=COLORS[index], lw=1.1 if index == 0 else 0.65,
                    linestyle=('-', '--', ':')[index % 3], label=label)
            timeline.add_trace(go.Scatter(
                x=flight.time, y=values, name=label, mode='lines', legendgroup=label,
                showlegend=(i == 0 or key == 'trans_ratio'),
                line={'color': COLORS[index], 'dash': ('solid', 'dash', 'dot')[index % 3]}),
                row=row, col=col)
        ax.set_title(title)
        if key != 'trans_ratio':
            finite = flight.values[key][np.isfinite(flight.values[key])]
            if len(finite) and np.all(finite > 0) and (threshold is None or np.all(threshold > 0)):
                ax.set_yscale('log')
                timeline.update_yaxes(type='log', row=row, col=col)
            else:
                ax.set_yscale('symlog', linthresh=1)
                ax.set_ylim(bottom=0)
        ax.grid(alpha=0.18)
    axes[0, 0].legend(ncol=3, fontsize=8, loc='lower center')
    for ax in axes[-1]:
        ax.set_xlabel('Elapsed time (s)')
    fig.suptitle(f'{flight.name} · {flight.valid.sum()} valid scans (spectra on logarithmic axes)')
    save_png(fig, out / 'overview.png')
    plt.close(fig)

    timeline.update_layout(height=850, template='plotly_white', title=f'{flight.name} · Spectra')
    timeline.update_xaxes(title_text='Elapsed time (s)', row=3)
    timeline.write_html(out / 'timeline.html', include_plotlyjs=embed_js)

    keep = flight.valid & np.isfinite(flight.position).all(axis=1)
    if not np.any(keep):
        return
    points, strength = flight.position[keep], flight.values['pose'][keep, 0]
    min_strength = float(strength.min())
    max_strength = max(min_strength + 1e-6, float(strength.max()))
    low = flight.flags['any'][keep]
    axis_indices = np.flatnonzero(low) if np.any(low) else np.argsort(strength)[:max(1, len(strength)//10)]
    axis_indices = axis_indices[np.linspace(0, len(axis_indices)-1, min(32, len(axis_indices)), dtype=int)]
    size = max(0.05, np.linalg.norm(np.ptp(points, axis=0)) * 0.045)
    t_axis, r_axis = flight.trans_axis[keep], flight.rot_axis_world[keep]
    fig, ax = plt.subplots(figsize=(7, 5.5), layout='constrained')
    dots = ax.scatter(points[:, 0], points[:, 1], c=strength, cmap='viridis', s=8,
                      norm=FuncNorm((np.log1p, np.expm1), vmin=min_strength, vmax=max_strength))
    ax.quiver(points[axis_indices, 0], points[axis_indices, 1],
              t_axis[axis_indices, 0], t_axis[axis_indices, 1], pivot='middle',
              angles='xy', scale_units='xy', scale=1 / size, color='#D55E00', width=0.003,
              label='Weakest translation axis')
    ax.legend(loc='upper center', bbox_to_anchor=(0.5, -0.19), frameon=False, fontsize=8)
    fig.colorbar(dots, ax=ax, label='λmin(A)', shrink=0.8)
    ax.set(xlabel='x (m)', ylabel='y (m)', title=f'{flight.name} · XY trajectory', aspect='equal')
    save_png(fig, out / 'trajectory.png')
    plt.close(fig)

    track = subplots(rows=1, cols=2, specs=[[{'type': 'xy'}, {'type': 'scene'}]],
                     subplot_titles=('XY trajectory', '3D trajectory'))
    level = np.log10(1 + strength)
    ticks = np.linspace(np.log10(1 + min_strength), np.log10(1 + max_strength), 5)
    hover = np.column_stack((flight.time[keep], strength))
    marker = {'color': level, 'coloraxis': 'coloraxis', 'size': 4}
    hovertemplate = 't=%{customdata[0]:.3f} s<br>λmin=%{customdata[1]:.5g}<extra></extra>'
    track.add_trace(go.Scattergl(x=points[:, 0], y=points[:, 1], mode='markers', marker=marker,
                                 customdata=hover, hovertemplate=hovertemplate, showlegend=False),
                    row=1, col=1)
    track.add_trace(go.Scatter3d(x=points[:, 0], y=points[:, 1], z=points[:, 2], mode='markers',
                                 marker=marker, customdata=hover, hovertemplate=hovertemplate,
                                 showlegend=False), row=1, col=2)
    for axis, name, color in ((t_axis, 'Weakest translation axis', '#D55E00'),
                              (r_axis, 'Weakest rotation axis (body → world)', '#CC79A7')):
        idx = axis_indices[np.isfinite(axis[axis_indices]).all(axis=1)]
        if not len(idx):
            continue
        anchor, direction = points[idx], axis[idx] * size
        segments = np.stack((anchor-direction/2, anchor+direction/2,
                             np.full_like(anchor, np.nan)), axis=1).reshape(-1, 3)
        track.add_trace(go.Scatter3d(x=segments[:, 0], y=segments[:, 1], z=segments[:, 2],
                                     mode='lines', line={'color': color, 'width': 4},
                                     legendgroup=name, name=name, hoverinfo='skip'), row=1, col=2)
        if axis is t_axis:
            track.add_trace(go.Scatter(x=segments[:, 0], y=segments[:, 1], mode='lines',
                                       line={'color': color}, legendgroup=name,
                                       showlegend=False, hoverinfo='skip'), row=1, col=1)
        tip = anchor + direction / 2
        track.add_trace(go.Cone(x=tip[:, 0], y=tip[:, 1], z=tip[:, 2],
                                u=direction[:, 0], v=direction[:, 1], w=direction[:, 2],
                                anchor='tip', sizemode='absolute', sizeref=size/4,
                                colorscale=[[0, color], [1, color]], showscale=False,
                                legendgroup=name, showlegend=False, hoverinfo='skip'),
                        row=1, col=2)
    track.update_layout(
        template='plotly_white', title=f'{flight.name} · Weakest joint eigenvalue and unsigned axes',
        height=650, legend={'orientation': 'h', 'y': -0.12},
        coloraxis={'colorscale': 'Viridis', 'cmin': ticks[0], 'cmax': ticks[-1],
                   'colorbar': {'title': 'λmin(A)', 'tickvals': ticks,
                                'ticktext': [f'{10**tick - 1:.3g}' for tick in ticks]}},
        scene={'aspectmode': 'data', 'xaxis_title': 'x (m)', 'yaxis_title': 'y (m)',
               'zaxis_title': 'z (m)'})
    track.update_xaxes(title_text='x (m)', row=1, col=1)
    track.update_yaxes(title_text='y (m)', scaleanchor='x', row=1, col=1)
    track.write_html(out / 'trajectory.html', include_plotlyjs=embed_js)


def plot_comparison(flights, out, embed_js):
    plt, go, subplots = figure_modules()
    from matplotlib.ticker import FormatStrFormatter, LogLocator, NullFormatter
    fig, axes = plt.subplots(3, 2, figsize=(12, 8), layout='constrained')
    panel = subplots(rows=3, cols=2, subplot_titles=TITLES, vertical_spacing=0.1)
    labels = [f'{f.name}\n(n={f.valid.sum()})' for f in flights]
    for i, (key, title, ax) in enumerate(zip(METRICS, TITLES, axes.flat)):
        row, col = i // 2 + 1, i % 2 + 1
        boxes = []
        for index, flight in enumerate(flights):
            series = flight.values[key][:, 0]
            series = series[np.isfinite(series)]
            if not len(series):
                continue
            lo, q1, med, q3, hi = np.percentile(series, (5, 25, 50, 75, 95))
            boxes.append({'whislo': lo, 'q1': q1, 'med': med, 'q3': q3, 'whishi': hi,
                          'fliers': [], 'position': index + 1})
            panel.add_trace(go.Box(
                x=[flight.name], name=flight.name, q1=[q1], median=[med], q3=[q3],
                lowerfence=[lo], upperfence=[hi], marker_color=COLORS[index % len(COLORS)],
                showlegend=False, boxpoints=False), row=row, col=col)
        art = ax.bxp(boxes, positions=[b['position'] for b in boxes], showfliers=False,
                     patch_artist=True, manage_ticks=False)
        for box, values in zip(art['boxes'], boxes):
            box.set_facecolor(COLORS[(values['position'] - 1) % len(COLORS)])
            box.set_alpha(0.45)
        ax.set_xticks(range(1, len(labels) + 1), labels, rotation=30 if len(labels) > 5 else 0)
        ax.set_title(title)
        ax.grid(axis='y', alpha=0.2)
        if key != 'trans_ratio':
            if boxes and min(box['whislo'] for box in boxes) > 0:
                ax.set_yscale('log')
                ax.yaxis.set_major_locator(LogLocator(subs=(1, 2, 5)))
                ax.yaxis.set_major_formatter(FormatStrFormatter('%g'))
                ax.yaxis.set_minor_formatter(NullFormatter())
                panel.update_yaxes(type='log', row=row, col=col)
            else:
                ax.set_yscale('symlog', linthresh=1)
                ax.set_ylim(bottom=0)
    fig.suptitle('Weakest eigenvalues by bag · Boxes P25–P75, whiskers P5–P95')
    save_png(fig, out / 'compare.png')
    plt.close(fig)
    panel.update_layout(template='plotly_white', height=940,
                        title='Weakest eigenvalues by bag · Boxes P25–P75, whiskers P5–P95')
    panel.write_html(out / 'compare.html', include_plotlyjs=embed_js)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    for name in ('analyze', 'compare'):
        cmd = commands.add_parser(name)
        cmd.add_argument('bag', nargs=1 if name == 'analyze' else '+', type=Path)
        cmd.add_argument('--out', type=Path, required=True)
        cmd.add_argument('--label', action='append', help='One display label per input bag')
        cmd.add_argument('--group', action='append', help='One group label per input bag')
        cmd.add_argument('--trans-threshold', type=float)
        cmd.add_argument('--rot-threshold', type=float)
        cmd.add_argument('--shared-plotly', action='store_true',
                         help='Use plotly.min.js in the same directory as each HTML')
    commands.choices['analyze'].add_argument('--measurement-variance', type=float,
                                              help='Add spectra of HᵀH / R using this scalar R')
    args = parser.parse_args()
    for threshold in (args.trans_threshold, args.rot_threshold):
        if threshold is not None and (not np.isfinite(threshold) or threshold < 0):
            parser.error('Thresholds must be finite and nonnegative')
    variance = getattr(args, 'measurement_variance', None)
    if variance is not None and (not np.isfinite(variance) or variance <= 0):
        parser.error('Measurement variance must be finite and positive')
    if any(option is not None and len(option) != len(args.bag) for option in (args.label, args.group)):
        parser.error('Supply exactly one --label and --group per bag when using those options')
    if args.command == 'compare' and len(args.bag) < 2:
        parser.error('compare needs at least two bags')
    labels = args.label or [p.stem for p in args.bag]
    if len(set(labels)) != len(labels):
        parser.error('Use unique display labels')
    groups = args.group or [''] * len(args.bag)
    try:
        flights = [read_flight(path, label, group, args)
                   for path, label, group in zip(args.bag, labels, groups)]
        args.out.mkdir(parents=True, exist_ok=True)
        js = 'directory' if args.shared_plotly else True
        write_summary(flights, args.out)
        if args.command == 'analyze':
            write_frames(flights[0], args.out, variance)
            plot_single(flights[0], args.out, js)
        else:
            plot_comparison(flights, args.out, js)
    except (AnyReaderError, OSError, ValueError) as exc:
        parser.exit(1, f'分析失败：{exc}\n')


if __name__ == '__main__':
    main()
