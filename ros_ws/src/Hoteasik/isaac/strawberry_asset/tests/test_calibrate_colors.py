import numpy as np
from PIL import Image

from calibrate_colors import center_crop_mean, class_means


def _img(tmp_path):
    a = np.zeros((100, 200, 3), np.uint8)
    a[:] = (0, 160, 0)
    a[25:75, 50:150] = (200, 0, 0)  # bbox = 가운데 (cx .5, cy .5, w .5, h .5) 전체가 빨강
    p = tmp_path / "x.png"
    Image.fromarray(a).save(p)
    return p


def test_center_crop_mean(tmp_path):
    img = np.asarray(Image.open(_img(tmp_path)))
    m = center_crop_mean(img, (0.5, 0.5, 0.5, 0.5))
    np.testing.assert_allclose(m, [200, 0, 0])


def test_class_means_reads_first_five_fields(tmp_path):
    p = _img(tmp_path)
    lbl = tmp_path / "x.txt"
    lbl.write_text("1 0.5 0.5 0.5 0.5 0.1 0.2 2 0.3 0.4 2 0.5 0.6 2\n")
    means = class_means([(p, lbl)])
    np.testing.assert_allclose(means[1]["srgb"], [200, 0, 0])
    assert means[1]["n"] == 1 and 0 not in means
