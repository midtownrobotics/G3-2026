package choreo.trajectory;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import org.wpilib.math.geometry.Pose2d;

public class Trajectory<SampleType extends TrajectorySample<SampleType>> {
  private final String name;
  private final List<SampleType> samples;
  private final List<Integer> splits;
  private final List<EventMarker> events;

  public Trajectory(
      String name, List<SampleType> samples, List<Integer> splits, List<EventMarker> events) {
    this.name = name;
    this.samples = samples;
    this.splits = splits;
    this.events = events;
  }

  public String name() {
    return name;
  }

  public List<SampleType> samples() {
    return samples;
  }

  public List<Integer> splits() {
    return splits;
  }

  public List<EventMarker> events() {
    return events;
  }

  public Optional<SampleType> getInitialSample(boolean mirrorForRedAlliance) {
    if (samples.isEmpty()) {
      return Optional.empty();
    }
    final var sample = samples.get(0);
    return Optional.of(mirrorForRedAlliance ? sample.flipped() : sample);
  }

  public Optional<SampleType> getFinalSample(boolean mirrorForRedAlliance) {
    if (samples.isEmpty()) {
      return Optional.empty();
    }
    final var sample = samples.get(samples.size() - 1);
    return Optional.of(mirrorForRedAlliance ? sample.flipped() : sample);
  }

  private Optional<SampleType> sampleInternal(double timestamp) {
    if (samples.isEmpty()) {
      return Optional.empty();
    } else if (samples.size() == 1) {
      return Optional.of(samples.get(0));
    }
    if (timestamp < samples.get(0).getTimestamp()) {

      return getInitialSample(false);
    }
    if (timestamp >= getTotalTime()) {

      return getFinalSample(false);
    }

    int low = 0;
    int high = samples.size() - 1;

    while (low != high) {
      int mid = (low + high) / 2;
      if (samples.get(mid).getTimestamp() < timestamp) {
        low = mid + 1;
      } else {
        high = mid;
      }
    }

    if (low == 0) {
      return Optional.of(samples.get(low));
    }

    var behindState = samples.get(low - 1);
    var aheadState = samples.get(low);

    if ((aheadState.getTimestamp() - behindState.getTimestamp()) < 1e-6) {
      return Optional.of(aheadState);
    }

    return Optional.of(behindState.interpolate(aheadState, timestamp));
  }

  public Optional<SampleType> sampleAt(double timestamp, boolean mirrorForRedAlliance) {
    Optional<SampleType> sample = sampleInternal(timestamp);
    return mirrorForRedAlliance ? sample.map(SampleType::flipped) : sample;
  }

  public Optional<Pose2d> getInitialPose(boolean mirrorForRedAlliance) {
    if (samples.isEmpty()) {
      return Optional.empty();
    }
    return getInitialSample(mirrorForRedAlliance).map(SampleType::getPose);
  }

  public Optional<Pose2d> getFinalPose(boolean mirrorForRedAlliance) {
    if (samples.isEmpty()) {
      return Optional.empty();
    }
    return getFinalSample(mirrorForRedAlliance).map(SampleType::getPose);
  }

  public double getTotalTime() {
    return getFinalSample(false).map(SampleType::getTimestamp).orElse(0.0);
  }

  public Pose2d[] getPoses() {
    return samples.stream().map(SampleType::getPose).toArray(Pose2d[]::new);
  }

  public Trajectory<SampleType> flipped() {
    var flippedStates = new ArrayList<SampleType>();
    for (var state : samples) {
      flippedStates.add(state.flipped());
    }
    return new Trajectory<SampleType>(this.name, flippedStates, this.splits, this.events);
  }

  public Trajectory<SampleType> mirrorX() {
    var flippedStates = new ArrayList<SampleType>();
    for (var state : samples) {
      flippedStates.add(state.mirrorX());
    }
    return new Trajectory<SampleType>(this.name, flippedStates, this.splits, this.events);
  }

  public Trajectory<SampleType> mirrorY() {
    var flippedStates = new ArrayList<SampleType>();
    for (var state : samples) {
      flippedStates.add(state.mirrorY());
    }
    return new Trajectory<SampleType>(this.name, flippedStates, this.splits, this.events);
  }

  public Trajectory<SampleType> rotateAround() {
    var flippedStates = new ArrayList<SampleType>();
    for (var state : samples) {
      flippedStates.add(state.rotateAround());
    }
    return new Trajectory<SampleType>(this.name, flippedStates, this.splits, this.events);
  }

  public List<EventMarker> getEvents(String eventName) {
    return events.stream().filter(event -> event.event.equals(eventName)).toList();
  }

  public Optional<Trajectory<SampleType>> getSplit(int splitIndex) {

    if (splitIndex < 0 || splitIndex >= splits.size()) {
      return Optional.empty();
    }
    int start = splits.get(splitIndex);
    int end = splitIndex + 1 < splits.size() ? splits.get(splitIndex + 1) + 1 : samples.size();
    var sublist = samples.subList(start, end);

    if (sublist.size() == 0) {
      return Optional.of(
          new Trajectory<SampleType>(
              this.name + "[" + splitIndex + "]", List.of(), List.of(), List.of()));
    }

    double startTime = sublist.get(0).getTimestamp();
    double endTime = sublist.get(sublist.size() - 1).getTimestamp();
    return Optional.of(
        new Trajectory<SampleType>(
            this.name + "[" + splitIndex + "]",
            sublist.stream().map(s -> s.offsetBy(-startTime)).toList(),
            List.of(),
            events.stream()
                .filter(e -> e.timestamp >= startTime && e.timestamp <= endTime)
                .map(e -> e.offsetBy(-startTime))
                .toList()));
  }

  @Override
  public boolean equals(Object obj) {
    if (!(obj instanceof Trajectory<?>)) {
      return false;
    }

    var other = (Trajectory<?>) obj;
    return this.name.equals(other.name)
        && this.samples.equals(other.samples)
        && this.splits.equals(other.splits)
        && this.events.equals(other.events);
  }
}
