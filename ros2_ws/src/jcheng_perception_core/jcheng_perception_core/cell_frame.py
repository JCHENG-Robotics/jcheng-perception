"""
Cell/world frame registry and validation (no ROS dependency).

A cell frame document is a measurement registry, not a TF publisher. Each edge
stores a rigid transform ``T_parent_child`` (row-major 4x4) that maps a point
in the child frame into the parent frame::

    p_parent = T_parent_child @ p_child

An edge also carries the method, date, residual summary and evidence that
justify it. The registry is deliberately fail-closed: a template with no
measured edge cannot be composed, and an edge that claims ``Verified`` without
samples or a residual is rejected.

The cell frame is the common root for the fixed workcell. It is not a
replacement for camera intrinsics, the wrist hand-eye (``wrist_tf.yaml``) or
the runtime static fallback (``frames.yaml``); see ``docs/CELL_FRAME.md``.
"""

import dataclasses
import datetime
import os
from typing import Dict, List, Optional

import numpy as np
import yaml

from .geometry import invert_transform

SCHEMA = 'jcheng.perception.cell_frame.v1'
ROOT_FRAME = 'cell'
BASIS_STATES = ('design_target', 'unmeasured', 'measured')
METHODS = (
    'drawing',
    'vendor_drawing',
    'touch_points',
    'pnp_tag',
    'hand_eye',
    'robot_world_hand_eye',
    'caliper',
)
VERIFICATION_STATES = (
    'Verified',
    'Partially verified',
    'Unverified',
    'Inconclusive',
)
_VERIFIED_STATES = ('Verified', 'Partially verified')
_ORTHONORMAL_ATOL = 1e-5


class CellFrameError(ValueError):
    """Raised when a cell frame document cannot be trusted."""


@dataclasses.dataclass(frozen=True)
class Residual:
    """Residual summary of a measured transform."""

    translation_rms_mm: float
    rotation_rms_deg: float
    held_out_max_mm: float
    samples: int

    def __post_init__(self):
        """Reject negative or non-finite residual values."""
        for name in (
                'translation_rms_mm', 'rotation_rms_deg',
                'held_out_max_mm'):
            value = getattr(self, name)
            if not np.isfinite(value) or value < 0.0:
                raise CellFrameError(
                    'residual.{} must be finite and non-negative'.format(name))
        if self.samples < 0:
            raise CellFrameError('residual.samples must be non-negative')


@dataclasses.dataclass(frozen=True)
class ViewBias:
    """Empirical correction of one view's *emitted* cell position.

    This is not part of the camera pose. The measured extrinsic stays as
    measured, and ``offset_m`` is added to the raw back-projected cell
    position when a target document is emitted - the same convention as
    ``config/view_bias.yaml``. It carries its own date, sample count and
    evidence so a provisional correction cannot pass as a calibration.
    """

    offset_m: np.ndarray
    sigma_m: np.ndarray
    calibration_id: str
    date: str
    evidence: str
    verification: str
    samples: int = 0
    note: str = ''

    @property
    def label(self):
        """Human-readable name for error messages."""
        return 'calibration {}'.format(self.calibration_id)


@dataclasses.dataclass(frozen=True)
class FrameEdge:
    """One measured parent-child transform."""

    parent: str
    child: str
    matrix: np.ndarray
    method: str
    calibration_id: str
    date: str
    evidence: str
    verification: str
    residual: Optional[Residual] = None
    note: str = ''
    view_bias: Optional[ViewBias] = None

    @property
    def label(self):
        """Human-readable edge name for error messages."""
        return '{} -> {}'.format(self.parent, self.child)


@dataclasses.dataclass(frozen=True)
class Jaw:
    """Measured parallel-jaw opening mapping of a tool.

    The opening is not a transform: it is the relation between the command
    value and the physical gap. The command path names the value
    ``position_rad`` but the deployed profile carries metres, and the 0x2A8
    feedback is millimetres, so the mapping is ``gap_mm = command_to_mm *
    command``. ``gap_samples_mm`` keeps the measured ``(command, feedback)``
    points that the factor is checked against.
    """

    closing_axis: str
    command_to_mm: float
    gap_samples_mm: tuple = ()
    tilt_deg: Optional[float] = None

    def gap_mm(self, command):
        """Return the modelled jaw gap in millimetres for a command value."""
        return self.command_to_mm * float(command)


@dataclasses.dataclass(frozen=True)
class Tool:
    """One measured tool offset attached to a dynamic parent frame.

    A tool offset is static relative to its parent (for example
    ``flange_link``), but the parent itself moves with the arm. It is therefore
    not part of the cell transform tree: compose the arm FK first, then apply
    the tool offset.
    """

    name: str
    parent: str
    child: str
    matrix: np.ndarray
    method: str
    calibration_id: str
    date: str
    evidence: str
    verification: str
    residual: Optional[Residual] = None
    note: str = ''
    jaw: Optional[Jaw] = None


@dataclasses.dataclass
class CellFrame:
    """A validated cell frame registry."""

    cell_id: str
    root_frame: str
    base_frame: str
    basis: str
    edges: List[FrameEdge]
    tools: List[Tool] = dataclasses.field(default_factory=list)
    description: str = ''
    units: str = 'm'
    handedness: str = 'right'
    boundaries: List[str] = dataclasses.field(default_factory=list)
    invalidation_triggers: List[str] = dataclasses.field(
        default_factory=list)

    @property
    def complete(self):
        """True when the registry has at least one measured edge."""
        return bool(self.edges) and self.basis == 'measured'


def _require_mapping(value, name):
    """Return a mapping or raise a descriptive error."""
    if not isinstance(value, dict):
        raise CellFrameError('{} must be a mapping'.format(name))
    return value


def _require_text(value, name):
    """Return a non-empty stripped string or raise."""
    if not isinstance(value, str) or not value.strip():
        raise CellFrameError('{} must be a non-empty string'.format(name))
    return value.strip()


def _require_date(value, name):
    """Parse an ISO 8601 date, accepting YAML date objects."""
    if isinstance(value, datetime.datetime):
        return value.date().isoformat()
    if isinstance(value, datetime.date):
        return value.isoformat()
    text = _require_text(value, name)
    try:
        return datetime.date.fromisoformat(text).isoformat()
    except ValueError as error:
        raise CellFrameError(
            '{} must be an ISO 8601 date (YYYY-MM-DD)'.format(name)) from error


def _finite_float(value, name):
    """Return a finite float or raise."""
    if isinstance(value, bool):
        raise CellFrameError('{} must be a number'.format(name))
    try:
        number = float(value)
    except (TypeError, ValueError) as error:
        raise CellFrameError('{} must be a number'.format(name)) from error
    if not np.isfinite(number):
        raise CellFrameError('{} must be finite'.format(name))
    return number


def _non_negative_int(value, name):
    """Return a non-negative int (bool is rejected) or raise."""
    if isinstance(value, bool) or not isinstance(value, int):
        raise CellFrameError('{} must be an integer'.format(name))
    if value < 0:
        raise CellFrameError('{} must be non-negative'.format(name))
    return value


def _parse_matrix(value, edge_label):
    """Validate a row-major homogeneous transform."""
    try:
        matrix = np.asarray(value, dtype=np.float64)
    except (TypeError, ValueError) as error:
        raise CellFrameError(
            '{}: matrix must be numeric'.format(edge_label)) from error
    if matrix.shape != (4, 4):
        raise CellFrameError(
            '{}: matrix must be 4x4, got {}'.format(
                edge_label, matrix.shape))
    if not np.all(np.isfinite(matrix)):
        raise CellFrameError(
            '{}: matrix contains NaN or Inf'.format(edge_label))
    if not np.allclose(
            matrix[3], [0.0, 0.0, 0.0, 1.0], atol=1e-9, rtol=0.0):
        raise CellFrameError(
            '{}: last row must be [0, 0, 0, 1]'.format(edge_label))
    rotation = matrix[:3, :3]
    if not np.allclose(
            rotation.T @ rotation, np.eye(3), atol=_ORTHONORMAL_ATOL,
            rtol=0.0):
        raise CellFrameError(
            '{}: rotation is not orthonormal'.format(edge_label))
    determinant = float(np.linalg.det(rotation))
    if abs(determinant - 1.0) > _ORTHONORMAL_ATOL:
        raise CellFrameError(
            '{}: rotation determinant must be +1, got {:.6f}'.format(
                edge_label, determinant))
    return matrix


def _parse_evidence(value, edge_label):
    """Validate a repository-relative evidence path."""
    text = _require_text(value, '{}: evidence'.format(edge_label))
    if os.path.isabs(text):
        raise CellFrameError(
            '{}: evidence must be repository-relative'.format(edge_label))
    parts = text.replace('\\', '/').split('/')
    if '..' in parts:
        raise CellFrameError(
            '{}: evidence must not contain ".."'.format(edge_label))
    return text


def _parse_residual(value, edge_label):
    """Validate a residual mapping."""
    mapping = _require_mapping(
        value, '{}: residual'.format(edge_label))
    return Residual(
        translation_rms_mm=_finite_float(
            mapping.get('translation_rms_mm'),
            '{}: residual.translation_rms_mm'.format(edge_label)),
        rotation_rms_deg=_finite_float(
            mapping.get('rotation_rms_deg'),
            '{}: residual.rotation_rms_deg'.format(edge_label)),
        held_out_max_mm=_finite_float(
            mapping.get('held_out_max_mm'),
            '{}: residual.held_out_max_mm'.format(edge_label)),
        samples=_non_negative_int(
            mapping.get('samples'),
            '{}: residual.samples'.format(edge_label)),
    )


_JAW_GAP_TOLERANCE_MM = 1.0


def _parse_vector3(value, name):
    """Return a finite 3-vector or raise."""
    try:
        vector = np.asarray(value, dtype=np.float64).reshape(-1)
    except (TypeError, ValueError) as error:
        raise CellFrameError('{} must be numeric'.format(name)) from error
    if vector.size != 3:
        raise CellFrameError(
            '{} must have 3 components, got {}'.format(name, vector.size))
    if not np.all(np.isfinite(vector)):
        raise CellFrameError('{} must be finite'.format(name))
    return vector


def _parse_view_bias(value, label):
    """Validate an optional emitted-target bias on an edge."""
    mapping = _require_mapping(value, '{}: view_bias'.format(label))
    offset = _parse_vector3(
        mapping.get('offset_m'), '{}: view_bias.offset_m'.format(label))
    sigma = _parse_vector3(
        mapping.get('sigma_m'), '{}: view_bias.sigma_m'.format(label))
    if np.any(sigma < 0.0):
        raise CellFrameError(
            '{}: view_bias.sigma_m must be non-negative'.format(label))
    verification = _require_text(
        mapping.get('verification'), '{}: view_bias.verification'.format(label))
    if verification not in VERIFICATION_STATES:
        raise CellFrameError(
            '{}: view_bias.verification {!r} is not one of {}'.format(
                label, verification, ', '.join(VERIFICATION_STATES)))
    samples = _non_negative_int(
        mapping.get('samples', 0), '{}: view_bias.samples'.format(label))
    if verification in _VERIFIED_STATES and samples < 1:
        raise CellFrameError(
            '{}: view_bias {} requires at least one sample'.format(
                label, verification))
    note = mapping.get('note', '')
    if note is None:
        note = ''
    if not isinstance(note, str):
        raise CellFrameError(
            '{}: view_bias.note must be a string'.format(label))
    return ViewBias(
        offset_m=offset,
        sigma_m=sigma,
        calibration_id=_require_text(
            mapping.get('calibration_id'),
            '{}: view_bias.calibration_id'.format(label)),
        date=_require_date(
            mapping.get('date'), '{}: view_bias.date'.format(label)),
        evidence=_parse_evidence(
            mapping.get('evidence'), '{}: view_bias'.format(label)),
        verification=verification,
        samples=samples,
        note=note.strip(),
    )


def _parse_jaw(value, label):
    """Validate an optional jaw opening mapping on a tool."""
    mapping = _require_mapping(value, '{}: jaw'.format(label))
    closing_axis = _require_text(
        mapping.get('closing_axis'), '{}: jaw.closing_axis'.format(label))
    command_to_mm = _finite_float(
        mapping.get('command_to_mm'), '{}: jaw.command_to_mm'.format(label))
    if command_to_mm <= 0.0:
        raise CellFrameError(
            '{}: jaw.command_to_mm must be positive'.format(label))
    tilt_value = mapping.get('tilt_deg')
    tilt_deg = None
    if tilt_value is not None:
        tilt_deg = _finite_float(
            tilt_value, '{}: jaw.tilt_deg'.format(label))
    raw_samples = mapping.get('gap_samples_mm') or []
    if not isinstance(raw_samples, list):
        raise CellFrameError(
            '{}: jaw.gap_samples_mm must be a list'.format(label))
    samples = []
    for index, entry in enumerate(raw_samples):
        sample_label = '{}: jaw.gap_samples_mm[{}]'.format(label, index)
        entry = _require_mapping(entry, sample_label)
        command = _finite_float(
            entry.get('command'), '{}.command'.format(sample_label))
        feedback = _finite_float(
            entry.get('feedback_mm'), '{}.feedback_mm'.format(sample_label))
        if feedback < 0.0:
            raise CellFrameError(
                '{}: feedback_mm must be non-negative'.format(sample_label))
        modelled = command_to_mm * command
        if abs(modelled - feedback) > _JAW_GAP_TOLERANCE_MM:
            raise CellFrameError(
                '{}: command {} models {:.1f} mm, measured {:.1f} mm'
                .format(sample_label, command, modelled, feedback))
        samples.append((command, feedback))
    return Jaw(
        closing_axis=closing_axis,
        command_to_mm=command_to_mm,
        gap_samples_mm=tuple(samples),
        tilt_deg=tilt_deg,
    )


def _parse_edge(entry, index):
    """Parse and validate one transform entry."""
    entry = _require_mapping(
        entry, 'transforms[{}]'.format(index))
    parent = _require_text(entry.get('parent'), 'transforms[{}].parent'.format(
        index))
    child = _require_text(entry.get('child'), 'transforms[{}].child'.format(
        index))
    if parent == child:
        raise CellFrameError(
            'transforms[{}]: parent and child are the same frame'.format(
                index))
    label = '{} -> {}'.format(parent, child)
    method = _require_text(
        entry.get('method'), '{}: method'.format(label))
    if method not in METHODS:
        raise CellFrameError(
            '{}: unknown method {!r}; expected one of {}'.format(
                label, method, ', '.join(METHODS)))
    verification = _require_text(
        entry.get('verification'), '{}: verification'.format(label))
    if verification not in VERIFICATION_STATES:
        raise CellFrameError(
            '{}: unknown verification {!r}; expected one of {}'.format(
                label, verification, ', '.join(VERIFICATION_STATES)))
    residual_value = entry.get('residual')
    residual = None
    if residual_value is not None:
        residual = _parse_residual(residual_value, label)
    if verification in _VERIFIED_STATES:
        if residual is None:
            raise CellFrameError(
                '{}: {} requires a residual block'.format(
                    label, verification))
        if verification == 'Verified' and residual.samples < 1:
            raise CellFrameError(
                '{}: Verified requires at least one sample'.format(label))
    note = entry.get('note', '')
    if note is None:
        note = ''
    if not isinstance(note, str):
        raise CellFrameError('{}: note must be a string'.format(label))
    bias_value = entry.get('view_bias')
    view_bias = None
    if bias_value is not None:
        view_bias = _parse_view_bias(bias_value, label)
    return FrameEdge(
        parent=parent,
        child=child,
        matrix=_parse_matrix(entry.get('matrix'), label),
        method=method,
        calibration_id=_require_text(
            entry.get('calibration_id'),
            '{}: calibration_id'.format(label)),
        date=_require_date(entry.get('date'), '{}: date'.format(label)),
        evidence=_parse_evidence(entry.get('evidence'), label),
        verification=verification,
        residual=residual,
        note=note.strip(),
        view_bias=view_bias,
    )


def _parse_tool(entry, index):
    """Parse and validate one tool offset."""
    entry = _require_mapping(entry, 'tools[{}]'.format(index))
    name = _require_text(entry.get('name'), 'tools[{}].name'.format(index))
    parent = _require_text(
        entry.get('parent'), 'tools[{}].parent'.format(index))
    child = _require_text(
        entry.get('child'), 'tools[{}].child'.format(index))
    if parent == child:
        raise CellFrameError(
            'tools[{}]: parent and child are the same frame'.format(index))
    label = 'tool {} ({} -> {})'.format(name, parent, child)
    method = _require_text(entry.get('method'), '{}: method'.format(label))
    if method not in METHODS:
        raise CellFrameError(
            '{}: unknown method {!r}; expected one of {}'.format(
                label, method, ', '.join(METHODS)))
    verification = _require_text(
        entry.get('verification'), '{}: verification'.format(label))
    if verification not in VERIFICATION_STATES:
        raise CellFrameError(
            '{}: unknown verification {!r}; expected one of {}'.format(
                label, verification, ', '.join(VERIFICATION_STATES)))
    residual_value = entry.get('residual')
    residual = None
    if residual_value is not None:
        residual = _parse_residual(residual_value, label)
    if verification in _VERIFIED_STATES:
        if residual is None:
            raise CellFrameError(
                '{}: {} requires a residual block'.format(
                    label, verification))
        if verification == 'Verified' and residual.samples < 1:
            raise CellFrameError(
                '{}: Verified requires at least one sample'.format(label))
    note = entry.get('note', '')
    if note is None:
        note = ''
    if not isinstance(note, str):
        raise CellFrameError('{}: note must be a string'.format(label))
    jaw_value = entry.get('jaw')
    jaw = None
    if jaw_value is not None:
        jaw = _parse_jaw(jaw_value, label)
    return Tool(
        name=name,
        parent=parent,
        child=child,
        matrix=_parse_matrix(entry.get('matrix'), label),
        method=method,
        calibration_id=_require_text(
            entry.get('calibration_id'),
            '{}: calibration_id'.format(label)),
        date=_require_date(entry.get('date'), '{}: date'.format(label)),
        evidence=_parse_evidence(entry.get('evidence'), label),
        verification=verification,
        residual=residual,
        note=note.strip(),
        jaw=jaw,
    )


def _validate_graph(cell_id, root_frame, base_frame, edges):
    """Check that the edges form one tree rooted at ``root_frame``."""
    children = {}
    for edge in edges:
        if edge.child in children:
            raise CellFrameError(
                '{}: duplicate child frame {!r}'.format(
                    cell_id, edge.child))
        children[edge.child] = edge
    if root_frame in children:
        raise CellFrameError(
            '{}: root frame {!r} must not be a child'.format(
                cell_id, root_frame))
    for edge in edges:
        if edge.parent != root_frame and edge.parent not in children:
            raise CellFrameError(
                '{}: {}: parent {!r} is neither the root nor a child'.format(
                    cell_id, edge.label, edge.parent))
    for edge in edges:
        seen = set()
        current = edge.child
        while current != root_frame:
            if current in seen:
                raise CellFrameError(
                    '{}: cycle detected at frame {!r}'.format(
                        cell_id, current))
            seen.add(current)
            parent_edge = children.get(current)
            if parent_edge is None:
                raise CellFrameError(
                    '{}: frame {!r} is not connected to root {!r}'.format(
                        cell_id, current, root_frame))
            current = parent_edge.parent
    if edges and base_frame != root_frame and base_frame not in children:
        raise CellFrameError(
            '{}: base_frame {!r} is not in the transform tree'.format(
                cell_id, base_frame))


def parse_cell_frame(document):
    """Validate a parsed YAML document and return a :class:`CellFrame`."""
    document = _require_mapping(document, 'cell frame document')
    schema = _require_text(document.get('schema'), 'schema')
    if schema != SCHEMA:
        raise CellFrameError(
            'schema must be {!r}, got {!r}'.format(SCHEMA, schema))
    cell = _require_mapping(document.get('cell'), 'cell')
    cell_id = _require_text(cell.get('id'), 'cell.id')
    root_frame = _require_text(cell.get('root_frame'), 'cell.root_frame')
    base_frame = _require_text(cell.get('base_frame'), 'cell.base_frame')
    basis = _require_text(cell.get('basis'), 'cell.basis')
    if basis not in BASIS_STATES:
        raise CellFrameError(
            'cell.basis must be one of {}'.format(', '.join(BASIS_STATES)))
    units = _require_text(cell.get('units', 'm'), 'cell.units')
    if units != 'm':
        raise CellFrameError('cell.units must be "m"')
    handedness = _require_text(
        cell.get('handedness', 'right'), 'cell.handedness')
    if handedness != 'right':
        raise CellFrameError('cell.handedness must be "right"')
    description = cell.get('description', '')
    if description is None:
        description = ''
    if not isinstance(description, str):
        raise CellFrameError('cell.description must be a string')
    boundaries = cell.get('boundaries', []) or []
    if not isinstance(boundaries, list) or not all(
            isinstance(item, str) for item in boundaries):
        raise CellFrameError('cell.boundaries must be a list of strings')
    triggers = cell.get('invalidation_triggers', []) or []
    if not isinstance(triggers, list) or not all(
            isinstance(item, str) for item in triggers):
        raise CellFrameError(
            'cell.invalidation_triggers must be a list of strings')
    raw_edges = document.get('transforms', [])
    if raw_edges is None:
        raw_edges = []
    if not isinstance(raw_edges, list):
        raise CellFrameError('transforms must be a list')
    edges = [_parse_edge(entry, index)
             for index, entry in enumerate(raw_edges)]
    raw_tools = document.get('tools', [])
    if raw_tools is None:
        raw_tools = []
    if not isinstance(raw_tools, list):
        raise CellFrameError('tools must be a list')
    tools = [_parse_tool(entry, index)
             for index, entry in enumerate(raw_tools)]
    names = set()
    for tool in tools:
        if tool.name in names:
            raise CellFrameError(
                'duplicate tool name {!r}'.format(tool.name))
        names.add(tool.name)
    if (edges or tools) and basis != 'measured':
        raise CellFrameError(
            'cell.basis must be "measured" when transforms or tools are '
            'present')
    if not edges and not tools and basis == 'measured':
        raise CellFrameError(
            'cell.basis "measured" requires at least one transform or tool')
    _validate_graph(cell_id, root_frame, base_frame, edges)
    return CellFrame(
        cell_id=cell_id,
        root_frame=root_frame,
        base_frame=base_frame,
        basis=basis,
        edges=edges,
        tools=tools,
        description=description.strip(),
        units=units,
        handedness=handedness,
        boundaries=list(boundaries),
        invalidation_triggers=list(triggers),
    )


def load_cell_frame(path):
    """Load and validate a cell frame YAML document."""
    with open(path, 'r', encoding='utf-8') as handle:
        document = yaml.safe_load(handle)
    return parse_cell_frame(document)


def transform_root_to(cell, frame):
    """Return ``T_root_frame`` by composing the parent chain."""
    if frame == cell.root_frame:
        return np.eye(4, dtype=np.float64)
    edges = {edge.child: edge for edge in cell.edges}
    chain = []
    current = frame
    while current != cell.root_frame:
        edge = edges.get(current)
        if edge is None:
            raise CellFrameError(
                '{}: frame {!r} is not connected to root {!r}'.format(
                    cell.cell_id, frame, cell.root_frame))
        chain.append(edge)
        current = edge.parent
    transform = np.eye(4, dtype=np.float64)
    for edge in reversed(chain):
        transform = transform @ edge.matrix
    return transform


def transform_between(cell, source, target):
    """Return ``T_source_target`` for two frames in the registry."""
    source_to_root = transform_root_to(cell, source)
    target_to_root = transform_root_to(cell, target)
    return invert_transform(source_to_root) @ target_to_root


def view_bias_for(cell, frame):
    """Return the registered emitted-target bias for a frame, or ``None``."""
    for edge in cell.edges:
        if edge.child == frame:
            return edge.view_bias
    return None


def apply_view_bias(cell, frame, document):
    """Return a copy of an emitted target document shifted by the view bias.

    ``document`` is the CLI/node target shape: ``center_m`` plus a
    ``transform`` whose translation is the same point. Both are shifted so the
    ``CellTarget`` consistency check keeps holding, and the applied offset is
    written back into the document as ``view_bias_m`` / ``view_bias_sigma_m``.
    A frame without a bias is returned unchanged.
    """
    bias = view_bias_for(cell, frame)
    if bias is None:
        return document
    return shift_target(document, bias)


def shift_target(document, bias):
    """Shift a target document by one :class:`ViewBias`.

    Split out from :func:`apply_view_bias` so a long-running node can resolve
    the bias once and reuse it per frame.
    """
    if not isinstance(document, dict) or 'center_m' not in document:
        raise CellFrameError('cannot apply a view bias without center_m')
    shifted = dict(document)
    center = np.asarray(document['center_m'], dtype=np.float64).reshape(-1)
    if center.size < 2:
        raise CellFrameError(
            'cannot apply a view bias to a {}D center'.format(center.size))
    used = min(center.size, bias.offset_m.size)
    center[:used] = center[:used] + bias.offset_m[:used]
    shifted['center_m'] = center.tolist()
    if 'transform' in document:
        transform = np.array(document['transform'], dtype=np.float64)
        transform[:3, 3] = transform[:3, 3] + bias.offset_m
        shifted['transform'] = transform.tolist()
    shifted['view_bias_m'] = bias.offset_m.tolist()
    shifted['view_bias_sigma_m'] = bias.sigma_m.tolist()
    return shifted


def missing_evidence(cell, repository_root):
    """Return the calibrations whose evidence path is missing on disk."""
    missing = []
    for edge in cell.edges:
        path = os.path.join(repository_root, edge.evidence)
        if not os.path.isfile(path):
            missing.append('{}: {}'.format(edge.label, edge.evidence))
        if edge.view_bias is not None:
            bias_path = os.path.join(repository_root, edge.view_bias.evidence)
            if not os.path.isfile(bias_path):
                missing.append('{}: {} ({})'.format(
                    edge.label, edge.view_bias.evidence,
                    edge.view_bias.calibration_id))
    for tool in cell.tools:
        path = os.path.join(repository_root, tool.evidence)
        if not os.path.isfile(path):
            missing.append(
                'tool {}: {}'.format(tool.name, tool.evidence))
    return missing


def summarize(cell):
    """Return a JSON-serialisable summary of the registry."""
    methods = sorted(
        {edge.method for edge in cell.edges}
        | {tool.method for tool in cell.tools})
    verification = {}
    for state in VERIFICATION_STATES:
        count = sum(1 for edge in cell.edges if edge.verification == state)
        if count:
            verification[state] = count
    frames = sorted({cell.root_frame, cell.base_frame}
                    | {edge.parent for edge in cell.edges}
                    | {edge.child for edge in cell.edges})
    return {
        'schema': SCHEMA,
        'cell_id': cell.cell_id,
        'basis': cell.basis,
        'root_frame': cell.root_frame,
        'base_frame': cell.base_frame,
        'frames': frames,
        'edge_count': len(cell.edges),
        'tool_count': len(cell.tools),
        'tools': [tool.name for tool in cell.tools],
        'methods': methods,
        'verification': verification,
        'complete': cell.complete,
    }
