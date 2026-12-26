"""A policy file from its numbers: output = (obs times P) times (obs times Q), plus b. Written as ONNX's protobuf by hand, so that no package is needed for it."""


import numpy as np


def _number(value):
    out = bytearray()
    while value > 127:
        out.append(value & 127 | 128)
        value >>= 7
    return bytes(out + bytes([value]))


def _field(number, value):
    if isinstance(value, int):
        return _number(number << 3) + _number(value)
    data = value.encode() if isinstance(value, str) else value
    return _number(number << 3 | 2) + _number(len(data)) + data


def _tensor(name, values):
    values = np.asarray(values, "<f4")
    return b"".join(_field(1, int(n)) for n in values.shape) + _field(2, 1) + _field(8, name) + _field(9, values.tobytes())


def _value(name, *shape):
    dims = b"".join(_field(1, _field(1, n)) for n in shape)
    return _field(1, name) + _field(2, _field(1, _field(1, 1) + _field(2, dims)))


def _node(kind, inputs, output):
    return b"".join(_field(1, i) for i in inputs) + _field(2, output) + _field(4, kind)


def policy_of(P, Q, b):
    n, m = np.shape(P)
    nodes = (("MatMul", ("obs", "P"), "Px"), ("MatMul", ("obs", "Q"), "Qx"), ("Mul", ("Px", "Qx"), "PxQx"), ("Add", ("PxQx", "b"), "action"))
    graph = (b"".join(_field(1, _node(*node)) for node in nodes) + _field(2, "made up") + b"".join(_field(5, _tensor(k, v)) for k, v in (("P", P), ("Q", Q), ("b", b))) +
             _field(11, _value("obs", 1, n)) + _field(12, _value("action", 1, m)))
    return _field(1, 8) + _field(7, graph) + _field(8, _field(1, "") + _field(2, 13))
