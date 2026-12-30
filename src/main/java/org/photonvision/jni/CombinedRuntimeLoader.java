package org.photonvision.jni;

import io.avaje.jsonb.Json;
import io.avaje.jsonb.JsonType;
import io.avaje.jsonb.Jsonb;
import java.io.BufferedInputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Paths;
import java.nio.file.StandardCopyOption;
import java.security.DigestInputStream;
import java.security.MessageDigest;
import java.security.NoSuchAlgorithmException;
import java.util.ArrayList;
import java.util.HexFormat;
import java.util.List;
import java.util.Map;
import java.util.Objects;
import java.util.concurrent.CopyOnWriteArrayList;
import org.photonvision.common.hardware.Platform;

public final class CombinedRuntimeLoader {
    private CombinedRuntimeLoader() {}

    private static String extractionDirectory;

    private static final Object extractCompleteLock = new Object();
    private static boolean extractAndVerifyComplete = false;
    private static List<String> filesAlreadyExtracted = new CopyOnWriteArrayList<>();

    public static synchronized String getExtractionDirectory() {
        return extractionDirectory;
    }

    private static synchronized void setExtractionDirectory(String directory) {
        extractionDirectory = directory;
    }

    private static String defaultExtractionRoot;

    public static synchronized String getDefaultExtractionRoot() {
        if (defaultExtractionRoot != null) {
            return defaultExtractionRoot;
        }
        String home = System.getProperty("user.home");
        defaultExtractionRoot = Paths.get(home, ".wpilib", "nativecache").toString();
        return defaultExtractionRoot;
    }

    public static String getPlatformPath() {
        String filePath;
        String arch = System.getProperty("os.arch");

        boolean intel32 = "x86".equals(arch) || "i386".equals(arch);
        boolean intel64 = "amd64".equals(arch) || "x86_64".equals(arch);

        if (System.getProperty("os.name").startsWith("Windows")) {
            if (intel32) {
                filePath = "/windows/x86/";
            } else {
                filePath = "/windows/x86-64/";
            }
        } else if (System.getProperty("os.name").startsWith("Mac")) {
            filePath = "/osx/universal/";
        } else if (System.getProperty("os.name").startsWith("Linux")) {
            if (intel32) {
                filePath = "/linux/x86/";
            } else if (intel64) {
                filePath = "/linux/x86-64/";
            } else if (Platform.isAthena()) {
                filePath = "/linux/athena/";
            } else if ("arm".equals(arch) || "arm32".equals(arch)) {
                filePath = "/linux/arm32/";
            } else if ("aarch64".equals(arch) || "arm64".equals(arch)) {
                filePath = "/linux/arm64/";
            } else {
                filePath = "/linux/nativearm/";
            }
        } else {
            throw new IllegalStateException();
        }

        return filePath;
    }

    private static String getLoadErrorMessage(String libraryName, UnsatisfiedLinkError ule) {
        StringBuilder msg = new StringBuilder(512);
        msg.append(libraryName)
                .append(" could not be loaded from path\n" + "\tattempted to load for platform ")
                .append(getPlatformPath())
                .append("\nLast Load Error: \n")
                .append(ule.getMessage())
                .append('\n');
        if (System.getProperty("os.name").startsWith("Windows")) {
            msg.append(
                    "A common cause of this error is missing the C++ runtime.\n"
                            + "Download the latest at https://support.microsoft.com/en-us/help/2977003/the-latest-supported-visual-c-downloads\n");
        }
        return msg.toString();
    }

    @Json
    public record ArchInfo(Map<String, String> fileHashes) {}

    @Json
    public record PlatformInfo(Map<String, ArchInfo> architectures) {}

    @Json
    public record ResourceInformation(

            String hash,

            Map<String, PlatformInfo> platforms,

            List<String> versions) {}

    public static <T> List<String> extractLibraries(Class<T> clazz, String resourceName)
            throws IOException {
        JsonType<ResourceInformation> jsonb = Jsonb.instance().type(ResourceInformation.class);
        ResourceInformation resourceInfo;
        try (var stream = clazz.getResourceAsStream(resourceName)) {
            resourceInfo = jsonb.fromJson(stream);
        }

        var platformPath = Paths.get(getPlatformPath());
        var platform = platformPath.getName(0).toString();
        var arch = platformPath.getName(1).toString();

        var platformInfo = resourceInfo.platforms().get(platform);
        if (platformInfo == null) {
            throw new IOException("Platform " + platform + " not found in resource information");
        }

        var archInfo = platformInfo.architectures().get(arch);
        if (archInfo == null) {
            throw new IOException("Architecture " + arch + " not found for platform " + platform);
        }

        Map<String, String> filenameToHash = archInfo.fileHashes();

        var extractionPathString = getExtractionDirectory();

        if (extractionPathString == null) {

            String combinedHash = resourceInfo.hash();

            var defaultExtractionRoot = getDefaultExtractionRoot();
            var extractionPath = Paths.get(defaultExtractionRoot, platform, arch, combinedHash);
            extractionPathString = extractionPath.toString();

            setExtractionDirectory(extractionPathString);
        }

        List<String> extractedFiles = new ArrayList<>();

        for (String file : filenameToHash.keySet()) {
            try (var stream = clazz.getResourceAsStream(file)) {
                Objects.requireNonNull(stream);

                var outputFile = Paths.get(extractionPathString, new File(file).getName());

                String fileHash = filenameToHash.get(file);

                extractedFiles.add(outputFile.toString());
                if (outputFile.toFile().exists()) {
                    if (hashEm(outputFile.toFile()).equals(fileHash)) {
                        continue;
                    } else {

                        System.err.println(
                                outputFile.toAbsolutePath().toString()
                                        + " failed validation - deleting and re-extracting");
                        outputFile.toFile().delete();
                    }
                }
                var parent = outputFile.getParent();
                if (parent == null) {
                    throw new IOException("Output file has no parent");
                }
                parent.toFile().mkdirs();

                try (var os = Files.newOutputStream(outputFile)) {
                    Files.copy(stream, outputFile, StandardCopyOption.REPLACE_EXISTING);
                }

                if (!hashEm(outputFile.toFile()).equals(fileHash)) {
                    throw new IOException("Hash of extracted file does not match expected hash");
                }
            }
        }

        return extractedFiles;
    }

    private static String hashEm(File f) throws IOException {
        try {
            MessageDigest fileHash = MessageDigest.getInstance("MD5");
            try (var dis =
                    new DigestInputStream(new BufferedInputStream(new FileInputStream(f)), fileHash)) {
                dis.readAllBytes();
            }
            var ret = HexFormat.of().formatHex(fileHash.digest());
            return ret;
        } catch (NoSuchAlgorithmException e) {
            throw new IOException("Unable to verify extracted native files", e);
        }
    }

    public static void loadLibrary(String libraryName, List<String> extractedFiles)
            throws IOException {
        String currentPath = null;
        try {
            for (var extractedFile : extractedFiles) {
                if (extractedFile.contains(libraryName)) {

                    currentPath = extractedFile;
                    System.load(extractedFile);
                    return;
                }
            }
            throw new IOException("Could not find library " + libraryName);
        } catch (UnsatisfiedLinkError ule) {
            throw new IOException(getLoadErrorMessage(currentPath, ule));
        }
    }

    public static <T> void loadLibraries(Class<T> clazz, String... librariesToLoad)
            throws IOException {
        synchronized (extractCompleteLock) {
            if (extractAndVerifyComplete == false) {

                filesAlreadyExtracted = extractLibraries(clazz, "/ResourceInformation.json");
                extractAndVerifyComplete = true;
            }

            for (var library : librariesToLoad) {
                loadLibrary(library, filesAlreadyExtracted);
            }
        }
    }
}
