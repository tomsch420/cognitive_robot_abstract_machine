"""
The decision cycle of an agent on a learned circuit: requests for instances of a class
made of the columns of a dataset, and how long every step of answering them takes.
"""

from __future__ import annotations

# %% imports
import copy
import dataclasses
import functools
import gc
import time
from dataclasses import dataclass, field
from datetime import timedelta
from enum import StrEnum

from typing_extensions import Callable, Generic, Iterator, TypeVar

from experiments.circuit_learning.datasets import BenchmarkDataset
from experiments.circuit_learning.rows import (
    AnsweredRequest,
    BenchmarkConfiguration,
    DecisionCycleCircuit,
    ModeCheck,
    RequestMode,
)
from experiments.experiment_definitions import ExperimentResult
from krrood.entity_query_language.factories import a, and_
from krrood.entity_query_language.query.match import Match
from krrood.parametrization.model_registries import DictRegistry
from krrood.parametrization.parameterizer import UnderspecifiedParameters
from krrood.parametrization.probabilistic_backend import ProbabilisticBackend
from krrood.probabilistic_models.probabilistic_circuit.tensorized.layered_probabilistic_circuit import (
    LayeredProbabilisticCircuit,
)
from krrood.probabilistic_models.seed_sequence import (
    ComparableSeedSequence,
    DependsOnSeedSequence,
)
from krrood.random_events.product_algebra import VariableMap
from krrood.random_events.variable import Symbolic, Variable

Value = TypeVar("Value")

# %% the class of a dataset


@dataclass(kw_only=True)
class DatasetClass:
    """
    A class with one attribute per column of a dataset, whose instances are its rows.
    """

    dataset: BenchmarkDataset
    """
    The dataset.
    """

    @functools.cached_property
    def attribute_names(self) -> dict[str, str]:
        """
        :return: The name of the attribute of every column, by the name of the column.
            The names are identifiers and sort as the variables of the dataset do.
        """
        variables = self.dataset.variables
        digits = len(str(len(variables)))
        return {
            variable.name: f"attribute_{position:0{digits}}"
            for position, variable in enumerate(variables)
        }

    @functools.cached_property
    def value_types(self) -> dict[str, type[StrEnum]]:
        """
        :return: The enumeration of the values of every symbolic column, by the name of
            the column, its members in the order of the domain of the variable.
        """
        return {
            variable.name: StrEnum(
                self.attribute_names[variable.name].title(),
                {
                    f"value_{position}": str(element)
                    for position, element in enumerate(variable.domain.all_elements)
                },
            )
            for variable in self.dataset.variables
            if isinstance(variable, Symbolic)
        }

    @functools.cached_property
    def instance_type(self) -> type:
        """
        :return: The class.
        """
        return dataclasses.make_dataclass(
            "Row",
            [
                (attribute, self.value_types.get(column, float))
                for column, attribute in self.attribute_names.items()
            ],
            kw_only=True,
            module=__name__,
        )

    def variables_of_attributes(self) -> list[Variable]:
        """
        :return: The variables a request ranges over, in the order of the variables of
            the dataset.
        """
        parameters = UnderspecifiedParameters(
            statement=a(self.instance_type), field_generation=ProbabilisticBackend()
        )
        return sorted(parameters.variables.values())

    def circuit_over_attributes(
        self, *, circuit: LayeredProbabilisticCircuit
    ) -> LayeredProbabilisticCircuit:
        """
        :param circuit: A circuit over the variables of the dataset.
        :return: A copy of it over the attributes of the class.
        """
        renamed = copy.deepcopy(circuit)
        renamed.update_variables(
            new_variables=VariableMap(
                dict(zip(self.dataset.variables, self.variables_of_attributes()))
            )
        )
        return renamed


# %% requests


@dataclass(kw_only=True)
class GivenValue:
    """
    A symbolic attribute whose value a request gives.
    """

    attribute_name: str
    """
    The attribute.
    """

    value: StrEnum
    """
    Its value.
    """


@dataclass(kw_only=True)
class GivenInterval:
    """
    A continuous attribute that a request restricts to an open interval.
    """

    attribute_name: str
    """
    The attribute.
    """

    lower: float
    """
    The lower bound.
    """

    upper: float
    """
    The upper bound.
    """


@dataclass(kw_only=True)
class InstanceRequest:
    """
    A request for instances of the class of a dataset that agree with what is given.
    """

    dataset_class: DatasetClass
    """
    The class.
    """

    values: list[GivenValue]
    """
    The symbolic attributes that are given.
    """

    intervals: list[GivenInterval]
    """
    The continuous attributes that are restricted.
    """

    def to_match(self) -> Match:
        """
        :return: The request in the entity query language.

        .. note:: The class only exists at run time, so its attributes are read by name.
        """
        match = a(self.dataset_class.instance_type)(
            **{given.attribute_name: given.value for given in self.values}
        )
        bounds = []
        for given in self.intervals:
            attribute = getattr(match, given.attribute_name)
            bounds.extend([attribute > given.lower, attribute < given.upper])
        return match.where(and_(*bounds)) if bounds else match


@dataclass(kw_only=True)
class RequestGeneration(DependsOnSeedSequence):
    """
    Draws requests from the test rows of a dataset, each of which gives a part of the
    attributes of one row.
    """

    dataset_class: DatasetClass
    """
    The class the requests ask for.
    """

    given_fraction: float = 0.5
    """
    The fraction of the attributes a request gives, rounded down to whole attributes.
    """

    interval_width: float = 1.0
    """
    The width of the interval around a continuous value, in standard deviations of the
    training rows.
    """

    def requests(self, *, number_of_requests: int) -> Iterator[InstanceRequest]:
        """
        :param number_of_requests: The number of requests.
        :return: The requests, the same ones for every circuit of the dataset.
        """
        dataset = self.dataset_class.dataset
        generator = self.seed_sequence.random_number_generator()
        columns = list(self.dataset_class.attribute_names)
        number_of_given = int(len(columns) * self.given_fraction)
        for _ in range(number_of_requests):
            row = dataset.test.iloc[int(generator.integers(len(dataset.test)))]
            given = generator.choice(len(columns), size=number_of_given, replace=False)
            yield self.request_of_row(
                row=row.to_dict(), columns=[columns[index] for index in sorted(given)]
            )

    def request_of_row(
        self, *, row: dict[str, str | float], columns: list[str]
    ) -> InstanceRequest:
        """
        :param row: The value of every column of a row.
        :param columns: The columns that are given.
        :return: The request that gives these columns of the row.
        """
        value_types = self.dataset_class.value_types
        names = self.dataset_class.attribute_names
        return InstanceRequest(
            dataset_class=self.dataset_class,
            values=[
                GivenValue(
                    attribute_name=names[column],
                    value=value_types[column](str(row[column])),
                )
                for column in columns
                if column in value_types
            ],
            intervals=[
                GivenInterval(
                    attribute_name=names[column],
                    lower=row[column] - self.interval_widths[column] / 2,
                    upper=row[column] + self.interval_widths[column] / 2,
                )
                for column in columns
                if column not in value_types
            ],
        )

    @functools.cached_property
    def interval_widths(self) -> dict[str, float]:
        """
        :return: The width of the interval of every continuous column, a column that is
            constant in the training rows treated as one of standard deviation one.
        """
        deviations = self.dataset_class.dataset.train.select_dtypes("float").std(ddof=0)
        widths = deviations.where(deviations > 0, 1.0) * self.interval_width
        return widths.to_dict()


# %% measurement


@dataclass(kw_only=True)
class TimedValue(Generic[Value]):
    """
    What a call returned and how long it took.
    """

    value: Value
    """
    The returned value.
    """

    duration: timedelta
    """
    The wall-clock time of the call.
    """

    @classmethod
    def from_call(cls, *, call: Callable[[], Value]) -> TimedValue[Value]:
        """
        :param call: A function without arguments.
        :return: The value and the time of calling it once.
        """
        start = time.perf_counter()
        value = call()
        return cls(value=value, duration=timedelta(seconds=time.perf_counter() - start))


@dataclass(kw_only=True)
class DecisionCycleMeasurement(DependsOnSeedSequence):
    """
    Answers requests with a stored circuit and measures every step.
    """

    dataset: BenchmarkDataset
    """
    The dataset the circuit was learned from.
    """

    configuration: BenchmarkConfiguration
    """
    The method and dataset of the circuit, in the setting the requests are answered in.
    """

    circuit: LayeredProbabilisticCircuit
    """
    The circuit, with host parameters.
    """

    number_of_requests: int = 100
    """
    The number of requests.
    """

    number_of_answers: int = 50
    """
    The number of answers a request asks for.
    """

    maximum_duration: timedelta = timedelta(minutes=10)
    """
    The time after which no further request is answered, and after which no further mode
    is computed.
    """

    seed_sequence: ComparableSeedSequence = field(
        default_factory=lambda: ComparableSeedSequence(entropy=(69,))
    )
    """
    The seed sequence of the requests.
    """

    @functools.cached_property
    def dataset_class(self) -> DatasetClass:
        """
        :return: The class the requests ask for.
        """
        return DatasetClass(dataset=self.dataset)

    @functools.cached_property
    def model(self) -> LayeredProbabilisticCircuit:
        """
        :return: The circuit over the attributes of the class.
        """
        return self.dataset_class.circuit_over_attributes(circuit=self.circuit)

    @functools.cached_property
    def backend(self) -> ProbabilisticBackend:
        """
        :return: The backend that answers the requests from samples of the circuit.
        """
        return ProbabilisticBackend(
            model_registry=DictRegistry(
                models={self.dataset_class.instance_type: self.model}
            ),
            number_of_samples=self.number_of_answers,
        )

    def run(self) -> Iterator[ExperimentResult]:
        """
        :return: The circuit, every answered request, the check whether the mode is
            exact, then the mode under every answered request if it is, each as soon as
            it is measured.

        .. note:: From then on, garbage collection ignores the objects that exist when
            the requests start, so that it does not interrupt a timed step.
        """
        requests = list(
            RequestGeneration(
                dataset_class=self.dataset_class, seed_sequence=self.seed_sequence
            ).requests(number_of_requests=self.number_of_requests)
        )
        gc.collect()
        gc.freeze()
        yield DecisionCycleCircuit(
            configuration=self.configuration, number_of_units=self.model.number_of_nodes
        )
        answered: dict[int, InstanceRequest] = {}
        for position, request in self.within_time(requests=dict(enumerate(requests))):
            result = self.answered_request(request=request, position=position)
            if result.number_of_answers:
                answered[position] = request
            yield result
        mode_check = TimedValue.from_call(call=self.model.has_tractable_mode)
        yield ModeCheck(
            configuration=self.configuration,
            has_tractable_mode=mode_check.value,
            mode_check_duration=mode_check.duration,
        )
        if not mode_check.value:
            return
        for position, request in self.within_time(requests=answered):
            yield self.request_mode(request=request, position=position)

    def within_time(
        self, *, requests: dict[int, InstanceRequest]
    ) -> Iterator[tuple[int, InstanceRequest]]:
        """
        :param requests: Requests by their positions.
        :return: The positions and requests, until :attr:`maximum_duration` after
            the first one is asked for.
        """
        start = time.monotonic()
        for position, request in requests.items():
            if time.monotonic() - start > self.maximum_duration.total_seconds():
                return
            yield position, request

    def request_mode(self, *, request: InstanceRequest, position: int) -> RequestMode:
        """
        :param request: A request that the circuit gives a probability.
        :param position: Its position among the requests.
        :return: The time of the mode under the request.
        """
        model = UnderspecifiedParameters(
            statement=request.to_match(), field_generation=self.backend
        ).resolve_conditioned_and_truncated_model(model=self.model)
        mode = TimedValue.from_call(call=model.log_mode_unchecked)
        return RequestMode(
            configuration=self.configuration,
            position=position,
            mode_duration=mode.duration,
        )

    def answered_request(
        self, *, request: InstanceRequest, position: int
    ) -> AnsweredRequest:
        """
        :param request: The request.
        :param position: Its position among the requests.
        :return: The time of every step, up to the one that leaves no answer.
        """
        translation = TimedValue.from_call(
            call=lambda: UnderspecifiedParameters(
                statement=request.to_match(), field_generation=self.backend
            )
        )
        parameters = translation.value
        result = AnsweredRequest(
            configuration=self.configuration,
            position=position,
            translation_duration=translation.duration,
        )
        conditioning = TimedValue.from_call(
            call=lambda: (
                self.model.conditional(
                    point=parameters.conditioning_assignments_from_literal_values
                ).distribution
            )
        )
        result.conditioning_duration = conditioning.duration
        model = conditioning.value
        if model is None:
            return result
        result.number_of_units_after_conditioning = model.number_of_nodes
        event = parameters.truncation_assignments_from_where_conditions
        if event:
            truncation = TimedValue.from_call(
                call=lambda: model.truncated(event=event).distribution
            )
            result.truncation_duration = truncation.duration
            if truncation.value is None:
                return result
            model = truncation.value
            result.number_of_units_after_truncation = model.number_of_nodes
        samples = TimedValue.from_call(
            call=lambda: model.sample(amount=self.number_of_answers)
        )
        result.sampling_duration = samples.duration
        result.likelihood_duration = TimedValue.from_call(
            call=lambda: model.log_likelihood(events=samples.value)
        ).duration
        answers = TimedValue.from_call(
            call=lambda: list(request.to_match().evaluate(backend=self.backend))
        )
        result.complete_duration = answers.duration
        result.number_of_answers = len(answers.value)
        return result
