"""Static support and shoulder sensitivity to independent print mass changes.

    python hollow/print_variation.py --project     # about the parts of the print project; the output is print_variation_project.txt
    python hollow/print_variation.py --settings mixed --fill 18 --modifier band9    # about a study's slices
"""
import argparse
from itertools import product
import json
from pathlib import Path
import tempfile

import numpy as np

import print_replay as prints
from print_replay import as_built
import check_paths  # spikes/handoff, added by print_replay


def project_parts():
    """Grams and centre of each part as the model has them."""
    import cadquery as cq

    params, out = prints.profiles.params, {}
    for name in prints.PARTS:
        solid = cq.importers.importStep(str(prints.profiles.ROOT / "hollow" / "parts" / f"{name}.step")).val()
        out[name] = params.part_grams(name, solid), list(params.part_centre_mm(name, solid))
        print(f"{name} {out[name][0]:.2f} g at {np.round(out[name][1], 2).tolist()} mm")
    return out


def corners(data, parts, amount):
    """Vary only the three plastic masses at the sliced centroids, in grams."""
    if not np.isfinite(amount) or not 0 < amount < min(parts[p][0] for p in prints.PARTS):
        raise ValueError("expected positive variation smaller than every print")
    for signs in product("-+", repeat=3):
        changes = [dict(body=body, grams=amount if sign == "+" else -amount, pos_mm=parts[name][1])
                   for name, body, sign in zip(prints.PARTS, prints.BODIES, signs, strict=True)]
        yield "".join(signs), as_built.with_masses(data, changes)


def accept(minima):
    margin, empty, loaded = minima
    return np.isfinite(minima).all() and margin >= 5. and empty >= 0. and loaded >= 0.


def target_checks(data, targets):
    """Minima in mm and mN m, with the limiting pose for each."""
    arm = as_built.armguard.Arm(data)
    values = []
    for index, row in targets:
        arm.set_stance(row[:10])
        margin, empty, loaded = arm.balance(*arm.fk(row[10:]))
        values.append((margin, arm.limit_empty - empty, arm.limit_loaded - loaded))
    values = 1000 * np.asarray(values)
    if not np.isfinite(values).all() or arm.margin_min != .005:
        raise ValueError("check target loads and guard threshold")
    return [(values[k, j], targets[k][0]) for j, k in enumerate(values.argmin(axis=0))]


def paths(work, models):
    """Use the existing replay on a scratch set of equipment cases, with the same legs."""
    sets, _, _ = check_paths.library.load()
    module = check_paths.support
    original = module.MODELS
    scratch = work / "variation.json"
    scratch.write_text(json.dumps(models))
    try:
        module.MODELS = scratch
        return [check_paths.replay(sets, playback) for playback in (False, True)]
    finally:
        module.MODELS = original


def mass_label(amount):
    # Round-trip the input float so distinct radii cannot share a replay key.
    return repr(float(amount)).removesuffix(".0")


def study(work, parts, amounts):
    import postures

    targets = [(i, row) for i, row in enumerate(postures.read_targets()[0])
               if i not in postures.UNREACHED + postures.OVER_LIMIT + postures.OVER_WITH_EQUIPMENT]
    if len(targets) != 85 - len(postures.OVER_WITH_EQUIPMENT):
        raise ValueError("review the target list")
    data = prints.prepare(work, parts)
    equipment = as_built.additions()
    layouts = len(as_built.support_models(data, equipment))
    models, results, groups = {}, {}, {}
    for amount in [0., *amounts]:
        cases = corners(data, parts, amount) if amount else [("000", data)]
        groups[amount] = []
        for signs, variant in cases:
            for layout, model in as_built.support_models(variant, equipment).items():
                key = f"{mass_label(amount)} {signs} {layout}"
                models[key] = model
                installed = dict(variant, mass=dict(variant["mass"], **model))
                results[key] = target_checks(installed, targets)
                groups[amount].append(key)
        if len(groups[amount]) != (8 * layouts if amount else layouts):
            raise ValueError("unexpected equipment or print combinations")

    replays = paths(work, models)
    for rows, expected in zip(replays, (29640, 88480), strict=True):
        if rows.keys() != models.keys() or any(
            sum(r[5] for r in samples if r[3] in ("out", "return")) != expected
            for samples in rows.values()
        ):
            raise ValueError("review the motion set")
    print("Variation in grams, signs in mount / forearm / wrist order. Each row is a minimum.")
    failed = False
    for amount, keys in groups.items():
        print(f"Independent +/- {mass_label(amount)} g, {len(keys)} cases")
        minima = []
        for index, label in enumerate(("target mm", "empty reserve mN m", "loaded reserve mN m")):
            (value, target), key = min((results[k][index], k) for k in keys)
            minima.append(value)
            print(f"  {label}: {value:.7f} at {target}, {key}")
        passed = accept(minima)
        for label, rows in zip(("stored", "grid"), replays, strict=True):
            (value, stance, name, direction, sample, _, _), key = min((min(rows[k]), k) for k in keys)
            passed &= value >= 5.
            print(f"  {label} mm: {value:.7f} at {stance} {name} {direction} {sample}, {key}")
        print("  PASS" if passed else "  FAIL")
        failed |= not passed
    return not failed


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--slicer", default="prusa-slicer")
    parser.add_argument("--settings", choices=prints.LINKS, default="mixed")
    parser.add_argument("--fill", type=int, choices=range(1, 100), metavar="PERCENT")
    parser.add_argument("--modifier", choices=prints.strength.MODIFIERS)
    parser.add_argument("--project", action="store_true", help="vary about the masses of the model, which are those of the sliced print project")
    parser.add_argument("--grams", type=float, nargs="+", default=[.25, .5, 1.])
    args = parser.parse_args()
    if not all(np.isfinite(x) and x > 0 for x in args.grams) or len(set(args.grams)) != len(args.grams):
        parser.error("use distinct positive mass changes")
    if args.project == bool(args.fill or args.modifier):
        parser.error("give either --project or --fill and --modifier")
    parts = project_parts() if args.project else prints.estimates(args.slicer, args.settings, args.fill, args.modifier)
    with tempfile.TemporaryDirectory() as folder:
        if not study(Path(folder), parts, args.grams):
            raise SystemExit("at least one print variation failed the static checks")
