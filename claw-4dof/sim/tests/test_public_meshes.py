"""Guard: the digital twin only ships its lightweight visual meshes."""

from claw import MODEL_PATH


def test_meshes_are_visual_shells():
    meshes = sorted((MODEL_PATH.parent / "meshes").glob("*.stl"))
    assert meshes, "no meshes found"
    for path in meshes:
        header = path.read_bytes()[:80]
        assert header.startswith(b"ULL visual shell"), (
            f"{path.name} is not a visual mesh for the twin; CAD and print files don't belong in this repo"
        )
