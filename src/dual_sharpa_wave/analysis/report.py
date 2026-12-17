"""Render after stopping the sender."""

from dual_sharpa_wave.joints import JOINT_SUFFIXES


def plot(recorder):
    if not recorder.events:
        return
    import matplotlib

    matplotlib.use('Agg')
    from matplotlib import pyplot as plt

    axes = recorder.meta['axes']
    fig, panels = plt.subplots(
        len(axes),
        len(recorder.node.sides),
        squeeze=False,
        figsize=(7 * len(recorder.node.sides), 2.5 * len(axes)),
        layout='constrained',
    )
    start = recorder.events[0]['stamp_ns']
    for col, side in enumerate(recorder.node.sides):
        for kind in ('target', 'write', 'feedback'):
            rows = [
                r for r in recorder.events if r['side'] == side and r['kind'] == kind and r['position']
            ]
            for panel, axis in zip(panels[:, col], axes):
                panel.plot(
                    [(r.get('done_ros_ns', r['stamp_ns']) - start) * 1e-9 for r in rows],
                    [r['position'][axis] for r in rows],
                    label=kind,
                    linewidth=1.0,
                )
                panel.set(title=side + ' ' + JOINT_SUFFIXES[axis], xlabel='ROS time (s)', ylabel='rad')
        panels[0, col].legend()
    fig.savefig(recorder.path / 'motion.png')
    plt.close(fig)
