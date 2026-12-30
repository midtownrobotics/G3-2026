package choreo.util;

import java.util.function.BiFunction;

public class ChoreoArrayUtil {

  public static boolean zipEquals(
      double[] arr1, double[] arr2, BiFunction<Double, Double, Boolean> check) {
    if (arr1 == null && arr2 == null) {
      return true;
    }
    if (arr1 != null && arr2 == null) {
      return false;
    }
    if (arr1 == null && arr2 != null) {
      return false;
    }

    if (arr1.length != arr2.length) {
      return false;
    }
    for (int i = 0; i < arr1.length; ++i) {
      if (!check.apply(arr1[i], arr2[i])) {
        return false;
      }
    }
    return true;
  }

  private ChoreoArrayUtil() {}
}
