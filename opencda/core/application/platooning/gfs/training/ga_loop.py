"""GA training loop for GFS parameter search."""

import json
import random
from pathlib import Path


class GFSGATrainer:
    """Runs selection, crossover, mutation, validation, and checkpointing."""

    def __init__(self, parameter_bounds, evaluator,
                 population_size=40, max_generations=30,
                 elite_count=2, crossover_rate=0.8,
                 mutation_rate=0.1, patience=8,
                 rng_seed=7, output_dir=None,
                 initial_population=None, seed_individual=None,
                 on_generation=None, batch_evaluator=None):
        self.parameter_bounds = list(parameter_bounds)
        self.evaluator = evaluator
        self.population_size = population_size
        self.max_generations = max_generations
        self.elite_count = elite_count
        self.crossover_rate = crossover_rate
        self.mutation_rate = mutation_rate
        self.patience = patience
        self.random = random.Random(rng_seed)
        self.output_dir = None if output_dir is None else Path(output_dir)
        self.initial_population = [
            list(individual) for individual in (initial_population or [])
        ]
        self.seed_individual = None if seed_individual is None else \
            list(seed_individual)
        self.on_generation = on_generation
        self.batch_evaluator = batch_evaluator

    def _random_gene(self, lower, upper):
        return self.random.uniform(lower, upper)

    def _random_individual(self):
        return [
            self._random_gene(lower, upper)
            for lower, upper in self.parameter_bounds
        ]

    def _clip_individual(self, individual):
        return [
            self._clip_gene(index, value)
            for index, value in enumerate(individual)
        ]

    def _perturb_seed(self, seed):
        perturbed = []
        for index, value in enumerate(seed):
            lower, upper = self.parameter_bounds[index]
            span = upper - lower
            offset = self.random.uniform(-0.15 * span, 0.15 * span)
            perturbed.append(self._clip_gene(index, value + offset))
        return perturbed

    def _initial_population(self):
        population = []
        for individual in self.initial_population:
            if len(individual) == len(self.parameter_bounds):
                population.append(self._clip_individual(individual))

        if self.seed_individual is not None and \
                len(self.seed_individual) == len(self.parameter_bounds):
            seed = self._clip_individual(self.seed_individual)
            population.insert(0, seed)
        else:
            seed = None

        while len(population) < self.population_size:
            if seed is not None and self.random.random() < 0.5:
                population.append(self._perturb_seed(seed))
            else:
                population.append(self._random_individual())
        return population[:self.population_size]

    def _clip_gene(self, index, value):
        lower, upper = self.parameter_bounds[index]
        return min(max(value, lower), upper)

    def _mutate(self, individual):
        mutated = list(individual)
        for index, value in enumerate(mutated):
            if self.random.random() >= self.mutation_rate:
                continue
            lower, upper = self.parameter_bounds[index]
            span = upper - lower
            value += self.random.uniform(-0.1 * span, 0.1 * span)
            mutated[index] = self._clip_gene(index, value)
        return mutated

    def _crossover(self, left, right):
        if self.random.random() >= self.crossover_rate:
            return list(left), list(right)
        child_a = []
        child_b = []
        for index, (gene_left, gene_right) in enumerate(zip(left, right)):
            alpha = self.random.random()
            value_a = alpha * gene_left + (1 - alpha) * gene_right
            value_b = alpha * gene_right + (1 - alpha) * gene_left
            child_a.append(self._clip_gene(index, value_a))
            child_b.append(self._clip_gene(index, value_b))
        return child_a, child_b

    def _tournament_pick(self, scored_population):
        contenders = self.random.sample(
            scored_population, min(3, len(scored_population)))
        contenders.sort(key=lambda item: item['fitness'], reverse=True)
        return contenders[0]['genes']

    def _score_population(self, population, generation):
        if self.batch_evaluator is not None:
            scored = self.batch_evaluator(population, generation)
            scored.sort(key=lambda item: item['fitness'], reverse=True)
            return scored

        scored = []
        for individual in population:
            result = self.evaluator(individual, generation)
            scored.append({
                'genes': list(individual),
                'cost': result['cost'],
                'fitness': result['fitness'],
                'individual_id': result.get('individual_id', ''),
                'metadata': result.get('metadata', {}),
            })
        scored.sort(key=lambda item: item['fitness'], reverse=True)
        return scored

    def _write_checkpoint(self, generation, best):
        if self.output_dir is None:
            return
        self.output_dir.mkdir(parents=True, exist_ok=True)
        payload = {
            'generation': generation,
            'best_genes': best['genes'],
            'best_cost': best['cost'],
            'best_fitness': best['fitness'],
            'metadata': best.get('metadata', {}),
        }
        with open(self.output_dir / 'best_individual.json', 'w',
                  encoding='utf-8') as output_file:
            json.dump(payload, output_file, indent=2)

    def run(self):
        """Execute the offline optimization loop."""

        population = self._initial_population()
        best_overall = None
        stagnant_generations = 0
        history = []

        for generation in range(self.max_generations):
            scored = self._score_population(population, generation)
            best = scored[0]
            history.append(best)
            self._write_checkpoint(generation, best)

            if best_overall is None or best['fitness'] > best_overall['fitness']:
                best_overall = best
                stagnant_generations = 0
            else:
                stagnant_generations += 1

            if self.on_generation is not None:
                self.on_generation(generation, scored, best_overall)

            if stagnant_generations >= self.patience:
                break

            next_population = [
                list(entry['genes'])
                for entry in scored[:self.elite_count]
            ]
            while len(next_population) < self.population_size:
                parent_a = self._tournament_pick(scored)
                parent_b = self._tournament_pick(scored)
                child_a, child_b = self._crossover(parent_a, parent_b)
                next_population.append(self._mutate(child_a))
                if len(next_population) < self.population_size:
                    next_population.append(self._mutate(child_b))
            population = next_population

        return {
            'best': best_overall,
            'history': history,
        }
