import { config } from "./config.js";
import { application } from "./server.js";
const cfg = config(),
  app = application(cfg);
app.server.listen(cfg.port, "0.0.0.0", () => {
  const address = app.server.address();
  if (address && typeof address !== "string")
    app.relay.log("server_listening", address.port + "/" + process.pid);
});
for (const signal of ["SIGTERM", "SIGINT"])
  process.once(signal, () => {
    app.relay.log("shutdown");
    app.close();
  });
