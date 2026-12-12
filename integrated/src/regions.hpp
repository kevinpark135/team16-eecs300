#pragma once

// REQUIRES: mask and cells each have room for width * height entries.
//           start is a marked cell in the grid.
// MODIFIES: Clears this region in mask and writes its indices to cells.
// EFFECTS: Returns the number of cells connected by edges or corners.
inline int collect_region(bool mask[], int width, int height, int start, int cells[]) {
  int count = 1;
  cells[0] = start;
  mask[start] = false;

  // Use the result array as a queue. Clear each cell as soon as it is added.
  for (int i = 0; i < count; ++i) {
    const int row = cells[i] / width;
    const int col = cells[i] % width;
    for (int y = row - 1; y <= row + 1; ++y) {
      if (y < 0 || y >= height) { continue; }
      for (int x = col - 1; x <= col + 1; ++x) {
        if (x < 0 || x >= width) { continue; }
        const int next = y * width + x;
        if (mask[next]) {
          mask[next] = false;
          cells[count++] = next;
        }
      }
    }
  }
  return count;
}
