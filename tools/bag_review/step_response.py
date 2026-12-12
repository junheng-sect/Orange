"""Response identification, adapted from Log analysis/tools/step_response.py
and scripts/analyze_{vsp_step_response,control_frequency}.py.

The Wiener estimate describes a logged target/measurement pair. It is not an
independent plant identification. Frequencies with little input energy or
poor coherence are excluded from the transfer estimate.
"""
import numpy as np
from scipy import signal
from scipy.ndimage import gaussian_filter1d


def segments(t, ok, max_gap):
    """Finite, monotonic, contiguous runs, preserving gaps and mode transitions."""
    indices = np.flatnonzero(ok)
    if len(indices) == 0:
        return
    delta = np.diff(t[indices])
    cuts = np.flatnonzero((np.diff(indices) != 1) | (delta <= 0) | (delta > max_gap)) + 1
    for start, end in zip(np.r_[0, cuts], np.r_[cuts, indices.size]):
        yield slice(indices[start], indices[end-1]+1)


def period(t):
    dt = np.diff(t)
    return float(np.median(dt[dt > 0])) if (dt > 0).any() else np.nan


def sample(t, y, query, *, step=False):
    """Never interpolate or carry a value past an outage, or outside coverage."""
    if len(t) < 2:
        return np.full(query.shape, np.nan)
    ix = np.searchsorted(t, query, side='right') - 1
    j = ix.clip(0, len(t)-2)
    need_interp = (query > t[j]) & (query < t[j+1])
    invalid = (ix < 0) | (query > t[-1]) | (need_interp & (t[j+1] - t[j] > 3 * period(t)))
    values = y[ix] if step else np.interp(query, t, y)
    return np.where(invalid, np.nan, values)


def uniform(signals, min_seconds=4., gate=None):
    """Longest common continuous interval, resampled at the slower source rate.

    Choose a real input timeline before allocating a grid. This bounds memory
    even with sparse timestamps spanning many hours.
    """
    if not signals or any(len(t) < 16 for t, _ in signals):
        return None
    periods = np.array([period(t) for t, _ in signals])
    if not np.all((periods >= .0001) & (periods <= .5)):
        return None
    slowest = int(np.argmax(periods))
    dt = periods[slowest]
    t = signals[slowest][0]
    valid = np.ones(len(t), bool) if gate is None else gate(t)
    for tx, y in signals:
        valid &= np.isfinite(y if tx is t else sample(tx, y, t))
    runs = segments(t, valid, 3*dt)
    run = max(runs, default=None, key=lambda s: t[s.stop-1] - t[s.start])
    if run is None or t[run][-1]-t[run][0] < min_seconds or len(t[run]) < 16:
        return None
    start, stop = t[run][[0, -1]]
    # Reject severe jitter and dropouts in *each* channel, including faster
    # channels whose entire outage could be hidden between slow samples.
    for (tx, _), step in zip(signals, periods):
        deltas = np.diff(tx[np.searchsorted(tx, start):np.searchsorted(tx, stop, 'right')])
        if (len(deltas) < 8 or (deltas > 3*step).any() or
                np.percentile(abs(deltas/step - 1), 95) > .5):
            return None
    grid = np.arange(int((stop-start)/dt)+1)*dt + start
    data = []
    for (tx, y), step in zip(signals, periods):
        if step < .9*dt and (stop-start)/step > 40:
            # Suppress aliases when bringing high-rate gyro data onto the
            # slower controller grid. Filter only within the accepted window.
            if (stop-start)/step > 3*len(tx):
                return None
            fast = np.linspace(start, stop, int((stop-start)/step)+1)
            vals = sample(tx, y, fast)
            sos = signal.butter(4, .8*step/dt, output='sos')
            data.append(np.interp(grid, fast, signal.sosfiltfilt(sos, vals)))
        else:
            data.append(np.interp(grid, tx, y))
    if not np.isfinite(data).all():
        return None
    return grid, np.array(data), dt


def frequency_response(x, y, dt, max_lag):
    """Return lag and H1 at supported frequencies. Positive lag means y follows x."""
    x, y = signal.detrend(np.array([x, y]))
    norms = np.linalg.norm(x) * np.linalg.norm(y)
    if norms <= 1e-12:
        return None
    n = len(x)
    lags = signal.correlation_lags(n, n) * dt
    near = np.abs(lags) <= max_lag
    corr = signal.correlate(y, x)[near] / norms
    best = int(np.argmax(corr))
    size = min(n // 2, round(8/dt))
    if size < 16:
        return None
    settings = dict(fs=1/dt, window='hann', nperseg=size, noverlap=size//2, detrend='linear')
    freq, xx = signal.welch(x, **settings)
    _, yy = signal.welch(y, **settings)
    _, xy = signal.csd(x, y, **settings)
    coherence = np.abs(xy)**2 / np.maximum(xx*yy, 1e-30)
    strong = (freq > 0) & (freq <= .4/dt) & (xx > xx.max()*10**(-3.6)) & (coherence >= .45)
    if not np.any(strong):
        return None
    peak = int(np.argmax(np.where(strong, xx, 0.)))
    lag = lags[near][best] if 0 < best < len(corr)-1 and corr[best] >= .3 else None
    # A single tone can produce several coherent Hann side lobes. Check the
    # full-length input spectrum too before attempting a step reconstruction.
    power = np.abs(np.fft.rfft(x*np.hanning(n)))**2
    centre = int(np.argmax(power))
    lobe = power[max(0, centre-2):centre+3].sum()
    broadband = strong.sum() >= 4 and lobe < .98*power.sum()
    return dict(f=freq, phase=np.where(strong, np.angle(xy, deg=True), np.nan),
                gain=np.where(strong, np.abs(xy)/np.maximum(xx, 1e-30), np.nan),
                coherence=coherence, peak=peak, lag=lag, corr=corr[best], broadband=broadband)


def metrics(t, response):
    """Times relative to the median of the final fifth of the response."""
    final = np.median(response[-max(1, len(t)//5):])
    if not np.isfinite(response).all() or final <= 1e-6:
        return None
    norm = response / final

    def crossing(level):
        i = np.flatnonzero(norm >= level)[0]
        if not i:
            return 0.
        return np.interp(level, norm[i-1:i+1], t[i-1:i+1])

    outside = np.flatnonzero(abs(norm-1) > .05)
    i = outside[-1]+1 if len(outside) else 0
    return dict(gain=final, rise=crossing(.9)-crossing(.1), error=1-final,
                overshoot=max(0., norm.max()-1), settling=t[i] if i < len(t) else None)


def identify(x, y, dt, *, rates=False, min_windows=10):
    """Hann sliding Wiener inverse and density-squared aggregate.

    x and y use rad/s for rates, m/s for velocities. Match the archive defaults
    (5 s Hann, stride 1/16, 40 or 2 Hz, minimum span .10 or .05 respectively).
    """
    horizon, excitation, cutoff = (1., .1, 40.) if rates else (2.5, .05, 2.)
    width, length = round(5/dt), round(horizon/dt)
    if width < 16 or width > len(x) or length < 8 or (rates and dt > .02):
        return None
    stride = max(1, width//16)
    starts = np.arange(0, len(x)-width+1, stride)
    usable = np.isfinite(x) & np.isfinite(y)
    selected = [i for i in starts if usable[i:i+width].all() and np.ptp(x[i:i+width]) >= excitation]
    if len(selected) < min_windows:
        return None
    hann = np.hanning(width)
    nfft = 1 << (max(128, 2*width)-1).bit_length()
    f = np.abs(np.fft.fftfreq(nfft, dt))
    mask = (f >= min(.4/dt, cutoff)).astype(float)
    smooth = gaussian_filter1d(mask, sigma=max(1e-3, (1-mask).sum()/6))
    floor = .1/(1-smooth+1e-9)
    curves = []
    for i in selected:
        sx = np.fft.fft(x[i:i+width]*hann, nfft)
        sy = np.fft.fft(y[i:i+width]*hann, nfft)
        impulse = np.fft.ifft(sy*sx.conj()/(np.abs(sx)**2 + floor)).real
        curves.append(np.cumsum(impulse[:length]))
    curves = np.array(curves)
    lo, hi = np.percentile(curves, [.5, 99.5])
    padding = .15 * max(hi-lo, .5)
    lo, hi = min(lo-padding, -.05), max(hi+padding, 1.05)
    bins = 512
    strength = np.linspace(lo, hi, bins)
    hist = np.histogram2d(np.tile(np.arange(length), len(curves)), curves.ravel(),
                          bins=[length, bins], range=[[0, length], [lo, hi]])[0]
    weights = gaussian_filter1d(hist, max(1., .035*bins/(hi-lo)), axis=1, mode='constant')**2
    if not (weights.sum(axis=1) > 0).all():
        return None
    response = (weights*strength).sum(axis=1)/weights.sum(axis=1)
    t = np.arange(length)*dt
    summary = metrics(t, response)
    if not summary:
        return None
    return dict(t=t, response=response, count=len(selected), first=selected[0]*dt,
                last=(selected[-1]+width-1)*dt, **summary)
