import app.freerouting.Freerouting;
import app.freerouting.core.RoutingJob;
import app.freerouting.core.RoutingJobState;
import app.freerouting.management.SessionManager;
import app.freerouting.settings.GlobalSettings;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.UUID;

/**
 * Headless FreeRouting 2.0.1 runner that waits for the scheduler to populate
 * non-empty Specctra SES output bytes before exiting, avoiding the CLI race
 * condition in FreeRouting 2.0.1 where 0-byte SES files can be written.
 */
public final class WaitForSession {
    public static void main(String[] args) {
        if (args.length < 3) {
            System.err.println("Usage: WaitForSession <input.dsn> <output.ses> <settings_dir>");
            System.exit(2);
        }
        try {
            route(Path.of(args[0]), Path.of(args[1]), Path.of(args[2]).toAbsolutePath());
            System.exit(0);
        } catch (Exception error) {
            error.printStackTrace();
            System.exit(1);
        }
    }

    private static void route(Path input, Path output, Path settingsDirectory) throws Exception {
        Files.createDirectories(settingsDirectory);
        GlobalSettings.setUserDataPath(settingsDirectory);
        GlobalSettings.lockUserDataPath();
        var settings = new GlobalSettings();
        Freerouting.globalSettings = settings;
        System.out.println("FreeRouting " + Freerouting.VERSION_NUMBER_STRING + " with SES completion wait");

        var session = SessionManager.getInstance().createSession(UUID.randomUUID(), "FreeRouting/2.0.1");
        var job = new RoutingJob(session.id);
        job.setInput(input.toFile());
        if (!job.tryToSetOutputFile(output.toFile())) {
            throw new IllegalArgumentException("Could not configure SES output: " + output);
        }
        var router = settings.routerSettings.clone();
        router.setLayerCount(job.input.statistics.layerCount);
        job.setSettings(router);
        session.addJob(job);
        job.state = RoutingJobState.READY_TO_START;

        while (true) {
            switch (job.state) {
                case COMPLETED:
                    if (job.output.size > 0) {
                        try (var data = job.output.getData()) {
                            byte[] bytes = data.readAllBytes();
                            if (bytes.length > 0) {
                                Files.write(output, bytes);
                                System.out.println("SES bytes written: " + bytes.length);
                                return;
                            }
                        }
                    }
                    break;
                case TERMINATED, CANCELLED, INVALID, TIMED_OUT:
                    throw new IllegalStateException("Routing job ended in " + job.state);
                default:
                    break;
            }
            Thread.sleep(250);
        }
    }
}
