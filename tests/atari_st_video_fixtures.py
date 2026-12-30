"""Netlist fixtures for the ST video part boundary tests.

fes kept these in tests/test_video_parts_build.py until it removed its own
ColecoVision core (fes #1729); only the ST's video part uses them now.
"""

import json

from scripts import atari_st_video_parts as video_parts
from scripts import coleco_expansion


def video_boundary_fixture(*, routed=False, aliases=True):
    clock = [9000]
    source = list(range(100, 132))
    request = list(range(200, 232))
    response = list(range(300, 328))
    top = {"cells": {}, "netnames": {video_parts.CLOCK: {"bits": clock}}}
    if aliases:
        top["netnames"].update(video_request={"bits": source},
                               video_plug_request={"bits": request},
                               video_response={"bits": response})
    key = "NEXTPNR_BEL" if routed else "BEL"
    for index, (name, bel) in enumerate(video_parts.boundary_bels().items()):
        datain, q = ["0"], [1000 + index]
        if name.startswith("plug_request_ff_"):
            bit = int(name.rsplit("_", 1)[1])
            datain, q = [source[bit]], [request[bit]]
        elif name.startswith("plug_response_ff_"):
            bit = int(name.rsplit("_", 1)[1])
            q = [response[bit]]
        top["cells"][video_parts.PREFIX + name] = {
            "type": "MISTRAL_FF", "attributes": {key: bel},
            "connections": {"CLK": clock, "DATAIN": datain, "Q": q},
        }
    return top



def add_boundary_route_throughs(
    top, *, nextpnr_commit=coleco_expansion.NEXTPNR_ROUTETHRU_REMAP
):
    """Add the compiler's paired buffers, including private routed aliases."""
    ground = 19000
    top["cells"]["$PACKER_GND"] = {
        "type": "MISTRAL_CONST", "connections": {"Q": [ground]}}
    top["netnames"]["$PACKER_GND"] = {
        "bits": [ground], "attributes": {"ROUTING": "frozen shared constant route"}}
    top["netnames"][video_parts.CLOCK]["attributes"] = {
        "ROUTING": "frozen pixel clock including retained anchor branches"}
    boundaries = [(name, cell) for name, cell in top["cells"].items()
                  if cell.get("type") == "MISTRAL_FF"]
    for index, (name, ff) in enumerate(boundaries):
        _, column, row, z = ff["attributes"]["NEXTPNR_BEL"].split(".")
        alm, half = int(z) // 6, int(z) % 6 == 4
        half = int(half)
        comb = "MISTRAL_MCOMB" if column == "28" else "MISTRAL_COMB"
        datain = ff["connections"]["DATAIN"]
        source = [ground] if datain == ["0"] else datain[:]
        stub = 20000 + index
        buffer_name = name + "$ROUTETHRU"
        top["cells"][buffer_name] = {
            "type": "MISTRAL_BUF", "parameters": {},
            "attributes": {
                "NEXTPNR_BEL": f"{comb}.{column}.{row}.{6 * alm + half}",
                "FES_PINMAP_V1": json.dumps({"count": 2, "pins": {
                    "A": [0, coleco_expansion.ROUTETHROUGH_INPUT_PINS[nextpnr_commit][half]],
                    "Q": [0, "COMBOUT"]}}).encode().hex()},
            "port_directions": {"A": "input", "Q": "output"},
            "connections": {"A": source, "Q": [stub]},
        }
        ff["connections"]["DATAIN"] = [stub]
        combout = f"WIRE.{column}.{row}.COMBOUT[{2 * alm + half}]"
        ffin = f"WIRE.{column}.{row}.FFIN[{4 * alm + 2 * half}]"
        route = f"{ffin};{combout}.{ffin};1;{combout};;1"
        for alias in (buffer_name + "$conn$Q", name + "$stub_alias"):
            top["netnames"][alias] = {
                "bits": [stub], "attributes": {"ROUTING": route}}
        # Shared input routes and the anchor's private stubs must remain
        # consistent with the complete, frozen FF/buffer pair.
        top["netnames"][name + "$source"] = {"bits": source}
        top["netnames"][name + "$conn$Q"] = {"bits": ff["connections"]["Q"][:]}

