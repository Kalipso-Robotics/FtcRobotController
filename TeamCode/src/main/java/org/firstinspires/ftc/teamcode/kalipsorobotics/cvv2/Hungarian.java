package org.firstinspires.ftc.teamcode.kalipsorobotics.cvv2;

import java.util.Arrays;

/**
 * Min-cost assignment (Kuhn-Munkres / Hungarian, potentials form, O(n^2 m)). Rectangular is fine.
 * Costs >= FORBIDDEN mean "not allowed" (outside the gate): such pairs come back unassigned.
 */
public final class Hungarian {
    public static final double FORBIDDEN = 1e9;

    private Hungarian() {
    }

    /** @return for each row, the column it gets, or -1. */
    public static int[] solve(double[][] cost) {
        int rows = cost.length;
        int cols = rows == 0 ? 0 : cost[0].length;
        int[] result = new int[rows];
        Arrays.fill(result, -1);
        if (rows == 0 || cols == 0) {
            return result;
        }
        // Square-pad so every row and column can be matched; padding costs FORBIDDEN and is dropped.
        int n = Math.max(rows, cols);
        double[] u = new double[n + 1], v = new double[n + 1];
        int[] p = new int[n + 1], way = new int[n + 1]; // p[col] = row matched to col (1-based)
        for (int i = 1; i <= n; i++) {
            p[0] = i;
            int j0 = 0;
            double[] minv = new double[n + 1];
            Arrays.fill(minv, Double.POSITIVE_INFINITY);
            boolean[] used = new boolean[n + 1];
            do {
                used[j0] = true;
                int i0 = p[j0], j1 = 0;
                double delta = Double.POSITIVE_INFINITY;
                for (int j = 1; j <= n; j++) {
                    if (used[j]) {
                        continue;
                    }
                    double cur = at(cost, i0 - 1, j - 1) - u[i0] - v[j];
                    if (cur < minv[j]) {
                        minv[j] = cur;
                        way[j] = j0;
                    }
                    if (minv[j] < delta) {
                        delta = minv[j];
                        j1 = j;
                    }
                }
                for (int j = 0; j <= n; j++) {
                    if (used[j]) {
                        u[p[j]] += delta;
                        v[j] -= delta;
                    } else {
                        minv[j] -= delta;
                    }
                }
                j0 = j1;
            } while (p[j0] != 0);
            do {
                int j1 = way[j0];
                p[j0] = p[j1];
                j0 = j1;
            } while (j0 != 0);
        }
        for (int j = 1; j <= n; j++) {
            int i = p[j] - 1, c = j - 1;
            if (i < rows && c < cols && cost[i][c] < FORBIDDEN) {
                result[i] = c;
            }
        }
        return result;
    }

    private static double at(double[][] cost, int i, int j) {
        return i < cost.length && j < cost[0].length ? Math.min(cost[i][j], FORBIDDEN) : FORBIDDEN;
    }
}
