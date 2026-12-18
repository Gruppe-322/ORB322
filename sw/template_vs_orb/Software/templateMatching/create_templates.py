from pathlib import Path

import cv2 as cv
from matplotlib import pyplot as plt


def create_rotated_templates(image_path=None, output_dir=None, crop_size=300):
    """Click a center and save 360 rotated crops; crop_size is in original pixels.

    Existing angle PNGs in output_dir are replaced. Close the selection window
    without clicking to cancel.
    """
    folder = Path(__file__).resolve().parent
    image_path = Path(image_path) if image_path is not None else folder / 'denmark.png'
    output_dir = Path(output_dir) if output_dir is not None else folder / 'rotatedTemplate'
    if not isinstance(crop_size, int) or crop_size <= 0:
        raise ValueError('crop_size must be a positive integer')

    image = cv.imread(str(image_path), cv.IMREAD_GRAYSCALE)
    if image is None:
        raise FileNotFoundError(f'Could not read {image_path}')

    height, width = image.shape[:2]
    scale = min(1.0, 1200 / width, 800 / height)
    preview = cv.resize(image, None, fx=scale, fy=scale, interpolation=cv.INTER_AREA)
    preview_height, preview_width = preview.shape[:2]

    fig, ax = plt.subplots()
    ax.imshow(preview, cmap='gray')
    ax.set_title(f'Click the template center ({crop_size} x {crop_size} original pixels)')
    ax.axis('off')
    plt.sca(ax)
    points = plt.ginput(1, timeout=0, mouse_stop=3)
    plt.close(fig)
    if not points:
        return None

    x, y = points[0]
    center = (x * width / preview_width, y * height / preview_height)
    output_dir.mkdir(parents=True, exist_ok=True)

    for angle in range(0, 360, 5):
        matrix = cv.getRotationMatrix2D(center, angle, 1.0)
        # Rotate the full source about the clicked point and translate that
        # point to the crop center. Render only the crop to avoid huge images.
        matrix[0, 2] += crop_size // 2 - center[0]
        matrix[1, 2] += crop_size // 2 - center[1]
        cropped = cv.warpAffine(image, matrix, (crop_size, crop_size))
        destination = output_dir / f'{angle}.png'
        if not cv.imwrite(str(destination), cropped):
            raise OSError(f'Could not write {destination}')

    print(f'Saved 360 templates to {output_dir}, centered at {center}')
    return center


if __name__ == '__main__':
    create_rotated_templates()
