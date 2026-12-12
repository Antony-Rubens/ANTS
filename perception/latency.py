"""Pose latency statistics (section 4.3, software only).

The project plan asks for at least 200 samples for one, two and three markers
and for median, p95 and p99. Thresholds come after this measurement, never
before it.
"""

REQUIRED_SAMPLES = 200


def _percentile(sorted_values, fraction):
    if not sorted_values:
        raise ValueError("no samples")
    if len(sorted_values) == 1:
        return sorted_values[0]
    position = fraction * (len(sorted_values) - 1)
    lower = int(position)
    upper = min(lower + 1, len(sorted_values) - 1)
    weight = position - lower
    return sorted_values[lower] * (1 - weight) + sorted_values[upper] * weight


def summarise_latency(samples, required=REQUIRED_SAMPLES):
    """Return median, p95 and p99 latency in seconds."""

    values = []
    for sample in samples:
        if not isinstance(sample, (int, float)) or isinstance(sample, bool):
            raise ValueError("each latency sample must be a number")
        if sample < 0:
            raise ValueError("latency cannot be negative")
        values.append(float(sample))
    if not values:
        raise ValueError("no latency samples")

    ordered = sorted(values)
    return {
        "count": len(ordered),
        "median_s": round(_percentile(ordered, 0.50), 6),
        "p95_s": round(_percentile(ordered, 0.95), 6),
        "p99_s": round(_percentile(ordered, 0.99), 6),
        "max_s": round(ordered[-1], 6),
        "required": required,
        "enough_samples": len(ordered) >= required,
        "note": ("" if len(ordered) >= required else
                 f"need {required} samples before setting pose-age thresholds"),
    }
