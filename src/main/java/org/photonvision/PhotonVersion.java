package org.photonvision;

import java.util.regex.Matcher;
import java.util.regex.Pattern;

@SuppressWarnings("doclint")
public final class PhotonVersion {
    public static final String versionString = "dev-v2027.0.0-alpha-2-67-g1f419c9d";
    public static final String buildDate = "2026-9-23 04:39:01";
    public static final boolean isRelease = !versionString.startsWith("dev");

    public static final String wpilibTargetVersion = "2027.0.0-alpha-7";
    public static final String opencvTargetVersion = "2027-4.13.0-3";

    public static final boolean versionMatches(String other) {
        String c = versionString;
        Pattern p = Pattern.compile("v[0-9]+.[0-9]+.[0-9]+");
        Matcher m = p.matcher(c);
        if (m.find()) {
            c = m.group(0);
        } else {
            return false;
        }
        m = p.matcher(other);
        if (m.find()) {
            other = m.group(0);
        } else {
            return false;
        }
        return c.equals(other);
    }
}
