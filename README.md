# McBride Labs

[Shane McBride Jr.’s portfolio](https://www.shanemcbridejr.com/) runs directly from the repository root on GitHub Pages. Start a local preview with `python3 -m http.server 8000` from this directory. No build step is required.

- `index.html` contains the six projects. Keep existing fragment IDs for shared links.
- `assets/site.css` supplies the shared layout and `assets/pages.css` styles the case study and member page. The WebP renders are illustrations. Keep test evidence and team CAD under `juniordesign/` and `vigil/`.
- `juniordesign/index.html` contains the controller listings and reads optional video and data links from `resources.json`. Keep the listings aligned with the downloadable C++ files.
- `members/members.js` uses Firebase Auth and Firestore. Access control belongs in Firestore rules. Never put private notes or credentials in this repository.
- Inter and DM Mono are served locally under their SIL Open Font Licenses in `assets/`.

Before release, check the phone menu with Escape, the component notes, grid/list views, project details, PDF links, videos, and controller downloads. Check member authentication on the authorized domain with an invited account. Preserve CNAME and the URLs printed on posters. Revert the release commit to roll back.
