import { useCallback, useEffect, useState, type FormEvent } from "react";
import { createRoot } from "react-dom/client";
import { api, useVideo } from "./link";
import "./style.css";
type Account = { name: string; role: "viewer" | "operator" };
function Login({ signed }: { signed: (a: Account) => void }) {
  const [busy, setBusy] = useState(false),
    [error, setError] = useState("");
  async function submit(e: FormEvent<HTMLFormElement>) {
    e.preventDefault();
    const fields = new FormData(e.currentTarget);
    setBusy(true);
    setError("");
    try {
      signed(await api("login", { username: fields.get("username"), password: fields.get("password") }));
    } catch (err) {
      const code = (err as Error).message;
      setError(
        code === "401"
          ? "Incorrect username or password."
          : code === "429"
            ? "Too many attempts. Try again in a minute."
            : "Unable to reach the sign-in service.",
      );
    } finally {
      setBusy(false);
    }
  }
  return (
    <main className="login">
      <form onSubmit={submit}>
        <label>
          Username
          <input name="username" autoComplete="username" required maxLength={64} />
        </label>
        <label>
          Password
          <input name="password" type="password" autoComplete="current-password" required />
        </label>
        <button type="submit" className="primary" disabled={busy}>
          {busy ? "Signing in…" : "Sign in"}
        </button>
        {error && <p role="alert">{error}</p>}
      </form>
    </main>
  );
}
function Dashboard({ expired }: { expired: () => void }) {
  const frame = useVideo(expired);
  const [error, setError] = useState("");
  async function logout() {
    try {
      await api("logout", {});
      expired();
    } catch {
      setError("Logout failed. Try again.");
    }
  }
  return (
    <main className="monitor">
      <button type="button" onClick={logout}>Logout</button>
      <div className="video">
        {frame ? (
          <img
            src={frame}
            alt="Live machine camera"
            onLoad={(e) => {
              const img = e.currentTarget,
                url = img.currentSrc;
              requestAnimationFrame(() => {
                if (img.isConnected && img.currentSrc === url && !document.hidden)
                  window.dispatchEvent(new Event("v01-presented"));
              });
            }}
          />
        ) : (
          <span role="status">Connecting to camera...</span>
        )}
      </div>
      {error && <p role="alert">{error}</p>}
    </main>
  );
}
function App() {
  const [user, setUser] = useState<Account | null>(null),
    [loading, setLoading] = useState(true);
  const expired = useCallback(() => setUser(null), []);
  useEffect(() => {
    api("session")
      .then(setUser)
      .catch(() => {})
      .finally(() => setLoading(false));
  }, []);
  return loading ? (
    <main className="login">
      <p role="status">Checking session…</p>
    </main>
  ) : user ? (
    <Dashboard expired={expired} />
  ) : (
    <Login signed={setUser} />
  );
}
createRoot(document.getElementById("root") as HTMLElement).render(<App />);
