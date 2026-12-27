"""A policy file as onnxruntime reads it, written by hand: tanh(obs @ W). The onnx package, which writes such files, is not on the Duck nor needed here."""

import numpy as np

FLOAT = 1                               # TensorProto.DataType


def _number(value):
    out = bytearray()
    while value > 127:
        out.append(value & 127 | 128)
        value >>= 7
    return bytes(out + bytes([value]))


def _field(number, value):
    """One field of a protobuf message: a number, or text, bytes or another message."""
    if isinstance(value, int):
        return _number(number << 3) + _number(value)
    data = value.encode() if isinstance(value, str) else value
    return _number(number << 3 | 2) + _number(len(data)) + data


def _tensor(name, values):
    values = np.asarray(values, "<f4")
    return b"".join(_field(1, n) for n in values.shape) + _field(2, FLOAT) + _field(8, name) + _field(9, values.tobytes())


def _port(name, *shape):
    dims = b"".join(_field(1, _field(1, n)) for n in shape)
    return _field(1, name) + _field(2, _field(1, _field(1, FLOAT) + _field(2, dims)))


def _node(kind, out, *takes):
    return b"".join(_field(1, t) for t in takes) + _field(2, out) + _field(4, kind)


def write(path, weights):
    """weights: actions x observations, as the tests' linear stand-in has them."""
    actions, seen = np.shape(weights)
    graph = (_field(1, _node("MatMul", "sum", "obs", "W")) + _field(1, _node("Tanh", "continuous_actions", "sum")) + _field(2, "tiny")
             + _field(5, _tensor("W", np.transpose(weights))) + _field(11, _port("obs", 1, seen)) + _field(12, _port("continuous_actions", 1, actions)))
    path.write_bytes(_field(1, 8) + _field(7, graph) + _field(8, _field(1, "") + _field(2, 17)))
    return path
