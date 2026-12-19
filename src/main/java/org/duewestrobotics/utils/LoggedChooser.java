package org.duewestrobotics.utils;

import java.util.List;
import java.util.function.Supplier;
import org.littletonrobotics.junction.networktables.LoggedNetworkChooser;

/**
 * LoggedChooser allows the creation of a LoggedNetworkChooser without manually making .addOption calls.
 */
public class LoggedChooser<T> {
  public record Option<T>(String label, T value) {}

  private final LoggedNetworkChooser<T> chooser;

  public LoggedChooser(String key, Option<T> defaultOption, List<Option<T>> options) {
    chooser = new LoggedNetworkChooser<T>(key);
    chooser.addDefault(defaultOption.label, defaultOption.value);;

    for (Option<T> option : options) {
      chooser.add(option.label(), option.value());
    }
  }

  public void add(Option<T> option) {
    chooser.add(option.label(), option.value());
  }

  public T get() {
    return chooser.get();
  }

  /** Convenience method for questionnaires that store Supplier<T>. */
  @SuppressWarnings("unchecked")
  public <R> R getSupplied() {
    return ((Supplier<R>) chooser.get()).get();
  }
}
