package frc.robot.vision.objectdetection.tracking;

import java.util.Arrays;
import java.util.List;
import java.util.function.ToDoubleBiFunction;

/** One-to-one assignment for both overlapping camera views and track updates. */
final class MinimumCostAssignment {

	private MinimumCostAssignment() {}

	/** Maximize the number of finite pairs, then minimize total distance. Each right index maps to a left index or -1. */
	static <L, R> int[] match(List<L> left, List<R> right, ToDoubleBiFunction<L, R> distance) {
		int[] matches = new int[right.size()];
		Arrays.fill(matches, -1);
		if (left.isEmpty() || right.isEmpty()) {
			return matches;
		}

		// Put the smaller set on the rows so the cost is bounded by rows² × columns.
		boolean transposed = left.size() > right.size();
		int rows = Math.min(left.size(), right.size());
		int columns = Math.max(left.size(), right.size());
		double[][] costs = new double[rows][columns];
		double scale = 1;
		for (int row = 0; row < rows; row++) {
			for (int column = 0; column < columns; column++) {
				double value = distance.applyAsDouble(left.get(transposed ? column : row), right.get(transposed ? row : column));
				costs[row][column] = value;
				if (Double.isFinite(value)) {
					scale = Math.max(scale, value);
				}
			}
		}
		int[] assignedRows = assign(costs, scale);
		for (int column = 0; column < columns; column++) {
			int row = assignedRows[column];
			if (row >= 0 && Double.isFinite(costs[row][column])) {
				matches[transposed ? row : column] = transposed ? column : row;
			}
		}
		return matches;
	}

	/** Rectangular Hungarian assignment. An ineligible edge costs more than all eligible edges together. */
	private static int[] assign(double[][] costs, double scale) {
		int rows = costs.length;
		int columns = costs[0].length;
		// The extra column starts each search with the row we want to add.
		int[] assignedRows = new int[columns + 1];
		Arrays.fill(assignedRows, -1);
		double[] rowPotential = new double[rows];
		double[] columnPotential = new double[columns + 1];
		double[] slack = new double[columns + 1];
		int[] predecessor = new int[columns];
		boolean[] visited = new boolean[columns + 1];
		for (int nextRow = 0; nextRow < rows; nextRow++) {
			Arrays.fill(visited, false);
			Arrays.fill(slack, Double.POSITIVE_INFINITY);
			int current = columns;
			assignedRows[current] = nextRow;
			while (assignedRows[current] >= 0) {
				visited[current] = true;
				int row = assignedRows[current];
				int next = -1;
				double step = Double.POSITIVE_INFINITY;
				for (int column = 0; column < columns; column++) {
					if (visited[column]) {
						continue;
					}
					double distance = costs[row][column];
					double cost = Double.isFinite(distance) ? distance / scale : rows + 1;
					double reducedCost = cost - rowPotential[row] - columnPotential[column];
					if (reducedCost < slack[column]) {
						slack[column] = reducedCost;
						predecessor[column] = current;
					}
					// At equal cost prefer a free column so ties do not require another search.
					boolean preferFreeColumn = next >= 0 && assignedRows[next] >= 0 && assignedRows[column] < 0;
					if (slack[column] < step || slack[column] == step && preferFreeColumn) {
						step = slack[column];
						next = column;
					}
				}
				for (int column = 0; column <= columns; column++) {
					if (visited[column]) {
						rowPotential[assignedRows[column]] += step;
						columnPotential[column] -= step;
					} else {
						slack[column] -= step;
					}
				}
				current = next;
			}

			// Retrace the cheapest path to the free column, reassigning earlier pairs if needed.
			while (current != columns) {
				assignedRows[current] = assignedRows[predecessor[current]];
				current = predecessor[current];
			}
		}
		return assignedRows;
	}

}
