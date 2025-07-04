import octomap
import numpy as np
import matplotlib.pyplot as plt

def load_octomap_to_2d_matrix(bt_file, ground_z=0.0, height_thresh=0.2, resolution=0.1):
    tree = octomap.OcTree(bt_file)

    occupied_points = []

    for it in tree.begin_leafs():
        if tree.isNodeOccupied(it):
            x, y, z = it.getX(), it.getY(), it.getZ()
            if ground_z - height_thresh <= z <= ground_z + height_thresh:
                occupied_points.append((x, y))

    if not occupied_points:
        print("Keine befüllten Zellen in Ground Ebene gefunden!")
        return None

    xs, ys = zip(*occupied_points)
    min_x, max_x = min(xs), max(xs)
    min_y, max_y = min(ys), max(ys)

    width = int(np.ceil((max_x - min_x) / resolution)) + 1
    height = int(np.ceil((max_y - min_y) / resolution)) + 1

    matrix = np.zeros((height, width), dtype=np.uint8)

    for x, y in occupied_points:
        mx = int((x - min_x) / resolution)
        my = int((y - min_y) / resolution)
        matrix[my, mx] = 1

    return matrix

if __name__ == "__main__":
    bt_file = "octomap.bt"
    matrix = load_octomap_to_2d_matrix(bt_file)

    if matrix is not None:
        plt.imshow(matrix, origin='lower', cmap='Greys')
        plt.title("2D Occupancy Matrix aus octomap.bt")
        plt.xlabel("X")
        plt.ylabel("Y")
        plt.show()
