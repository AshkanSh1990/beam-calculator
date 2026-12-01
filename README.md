# Beam Calculator – app version

A 2D beam calculator that you can install on your phone like an app.
It works offline and does not send any data anywhere.

## What is in this folder

| File | What it does |
|---|---|
| `index.html` | The page (structure) |
| `style.css` | The look (colors, sizes, layout) |
| `app.js` | The calculation and the drawings |
| `manifest.webmanifest` | Tells Android the app name, icon and colors |
| `sw.js` | Offline helper: keeps a copy of the files on the phone |
| `icons/` | App icons (keep this folder name) |

---

## Part A – Put it online with GitHub Pages (once, on your PC)

Android only installs web apps that come from a secure `https://` address.
GitHub Pages gives you one for free.

1. Go to **github.com** and sign in (or create a free account).
   - Turn on two-factor login: **Settings → Password and authentication → Enable two-factor authentication**.
2. Top right: **+ → New repository**.
   - Name: `beam-calculator`
   - Visibility: **Public** (needed for free GitHub Pages)
   - Click **Create repository**.
3. On the new page, click **uploading an existing file**
   (or **Add file → Upload files**).
4. Unzip `beam-calculator-app.zip` on your PC. Open the folder, select **everything inside it**
   (including the `icons` folder) and drag it into the browser window.
   Then click **Commit changes**.
5. Go to **Settings → Pages** (left menu).
   - Source: **Deploy from a branch**
   - Branch: **main**, folder: **/ (root)** → **Save**
6. Wait 1–2 minutes and reload the page. At the top you will see:
   `Your site is live at https://YOUR-NAME.github.io/beam-calculator/`
   Make sure **Enforce HTTPS** is ticked (it normally is).

## Part B – Install it on your Google Pixel

1. Open **Chrome** on the phone and go to `https://YOUR-NAME.github.io/beam-calculator/`
2. Tap **⋮** (top right) → **Install app** (on some versions: **Add to Home screen → Install**).
3. The app icon appears on your home screen. Open it from there: it runs full-screen.
4. Test offline: turn on airplane mode and open the app. It should still work.

Tip: the blue button at the bottom right jumps between **inputs** and **results**.

## Part C – If you change the code later

1. Edit the files on your PC.
2. Open `sw.js` and raise the version, for example `beam-calc-v1.0.0` → `beam-calc-v1.0.1`.
   (Without this, phones keep the old copy.)
3. Upload the changed files to GitHub again (**Add file → Upload files → Commit changes**).
4. On the phone, open the app once while online, close it, and open it again. You now have the new version.

---

## Security – what was done and what to keep in mind

**Built into the app**
- No internet connections, no outside code, no tracking, no ads. Everything is in these files.
- A strict security rule (Content-Security-Policy in `index.html`) blocks any script that does not come from the app's own files.
- Saved inputs are checked when the app starts; damaged or manipulated saved data is ignored.
- The offline helper (`sw.js`) only handles the app's own files and never touches other websites.
- The app runs inside Chrome's sandbox: it cannot reach your photos, contacts, files, or install anything.
- Your inputs are stored only on your phone (in the app's own storage). Uninstalling the app deletes them.

**Your part**
- Use two-factor login on GitHub. Only your account can change the files – and with that, the app.
- Only upload files you got from here or changed yourself. Never paste code from unknown sources into `app.js`.
- The repository is public: anyone can read the code. That is fine, there is nothing secret in it.
  Do not put passwords or company data into these files.
- Install the app only from your own `github.io` address.
