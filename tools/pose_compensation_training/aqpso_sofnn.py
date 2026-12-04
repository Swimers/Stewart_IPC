"""AQPSO-SOFNN training core extracted from train_aqpso_sofnn_compensation.py.

The rule search, Gaussian membership, TSK term order, ridge fit and fitness
penalty follow the source implementation. The dataset and export live in the CLI.
"""

import numpy as np


POP_SIZE = 36
RULE_NUM_MIN = 2
RULE_NUM_MAX = 12
RIDGE_LAMBDA = 1e-4


def regressor_matrix(inputs, center, width):
    difference = (inputs[:, None, :] - center.T) / width.T
    activation = np.exp(-np.sum(difference**2, axis=2))
    denominator = np.maximum(activation.sum(axis=1, keepdims=True), np.finfo(float).tiny)
    rules = activation / denominator
    return np.concatenate([rules, *(rules * axis[:, None] for axis in inputs.T)], axis=1)


def fit_particle(particle, rule_count, inputs, targets):
    center, width = np.split(particle[:, :rule_count], 2)
    regressors = regressor_matrix(inputs, center, width)
    gram = regressors.T @ regressors
    gram.flat[::len(gram) + 1] += RIDGE_LAMBDA
    weights = np.linalg.solve(gram, regressors.T @ targets)
    rmse = np.sqrt(np.mean((regressors @ weights - targets) ** 2))
    return float(rmse * (1.0 + 0.01 * rule_count)), weights


def train(inputs, targets, *, seed, iterations):
    rng = np.random.default_rng(seed)
    dimensions = inputs.shape[1]
    particles = np.empty((POP_SIZE, 2 * dimensions, RULE_NUM_MAX))
    particles[:, :dimensions, :] = rng.uniform(0.0, 1.0, (POP_SIZE, dimensions, RULE_NUM_MAX))
    particles[:, dimensions:, :] = rng.uniform(0.25, 1.25, (POP_SIZE, dimensions, RULE_NUM_MAX))
    rule_counts = rng.integers(RULE_NUM_MIN, RULE_NUM_MAX + 1, size=POP_SIZE)
    personal_best = particles.copy()
    personal_fitness = np.array([
        fit_particle(particle, count, inputs, targets)[0]
        for particle, count in zip(particles, rule_counts)
    ])
    best_index = int(personal_fitness.argmin())
    best_fitness = personal_fitness[best_index]
    global_best = personal_best[best_index].copy()

    for step in range(1, iterations + 1):
        anneal = 1.0 / (1.0 + np.exp(20.0 * (step / iterations - 0.5)))
        beta = 0.368 + (1.781 - 0.368) * anneal
        distance = 0.6 + (1.2 - 0.6) * anneal
        margin = 0.01 + (0.25 - 0.01) * anneal
        mean_best = personal_best.mean(axis=0)

        for index, count in enumerate(rule_counts):
            active = particles[index, :, :count]
            global_active = global_best[:, :count]
            eta = np.exp(-((active - global_active) / distance) ** 2)
            mixing = rng.random(active.shape)
            uniform = np.maximum(rng.random(active.shape), 1e-12)
            attractor = (eta * mixing * personal_best[index, :, :count]
                         + (1.0 - eta) * (1.0 - mixing) * global_active)
            direction = np.where(uniform >= 0.5, -1.0, 1.0)
            active[:] = attractor + beta * np.abs(mean_best[:, :count] - active) * np.log(1.0 / uniform) * direction
            active[:dimensions] = np.clip(active[:dimensions], margin * rng.random(), 1.0 - margin * rng.random())
            active[dimensions:] = np.clip(active[dimensions:], 0.25 + margin * rng.random(), 1.25 - margin * rng.random())
            fitness, _ = fit_particle(particles[index], count, inputs, targets)
            if fitness < personal_fitness[index]:
                personal_best[index] = particles[index]
                personal_fitness[index] = fitness
                if fitness < best_fitness:
                    best_index, best_fitness = index, fitness
                    global_best = personal_best[index].copy()

    rule_count = int(rule_counts[best_index])
    _, weights = fit_particle(global_best, rule_count, inputs, targets)
    center, width = np.split(global_best[:, :rule_count], 2)
    return center, width, weights
