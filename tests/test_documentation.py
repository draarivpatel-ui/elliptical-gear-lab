import re
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]


class TestDocumentationHonesty(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.readme = (REPO_ROOT / "README.md").read_text(encoding="utf-8")
        cls.worksheet = (REPO_ROOT / "INSTRUCTABLES_WORKSHEET.md").read_text(encoding="utf-8")
        cls.html = (REPO_ROOT / "index.html").read_text(encoding="utf-8")
        cls.all_docs = cls.readme + "\n" + cls.worksheet

    def test_required_documents_exist(self):
        self.assertIn("EllipticalGearLab", self.readme)
        self.assertIn("Made with Math", self.worksheet)
        self.assertIn("January 25, 2027", self.worksheet)

    def test_cad_render_only_disclosure_is_explicit(self):
        self.assertIn("CAD-render-only", self.worksheet)
        self.assertIn("does **not** claim", self.worksheet)
        self.assertIn("does **not** claim", self.readme)
        self.assertIn("not a rated power-transmission", self.readme + self.worksheet + self.html)

    def test_no_fabricated_first_person_physical_claims(self):
        fabricated_patterns = [
            r"\bI printed\b",
            r"\bwe printed\b",
            r"\bI assembled\b",
            r"\bwe assembled\b",
            r"\bI photographed the printed\b",
            r"\btested on my printer\b",
            r"\bphysical testing confirmed\b",
            r"\bmeasured backlash was\b",
        ]
        for pattern in fabricated_patterns:
            with self.subTest(pattern=pattern):
                self.assertIsNone(re.search(pattern, self.all_docs, flags=re.IGNORECASE))

    def test_no_pii_or_machine_specific_paths(self):
        forbidden = [
            "/Users/",
            "C:\\Users\\",
            "\\home\\",
            "@gmail.com",
            "@outlook.com",
            "@hotmail.com",
        ]
        for token in forbidden:
            with self.subTest(token=token):
                self.assertNotIn(token, self.all_docs)
        emails = re.findall(r"[A-Za-z0-9._%+-]+@[A-Za-z0-9.-]+\.[A-Za-z]{2,}", self.all_docs)
        self.assertEqual(emails, [])


    def test_committed_manifest_uses_portable_relative_file_names(self):
        manifest_path = REPO_ROOT / "build" / "generation_manifest.json"
        self.assertTrue(manifest_path.is_file())
        manifest_text = manifest_path.read_text(encoding="utf-8")
        self.assertNotIn("/Users/", manifest_text)
        self.assertNotIn("C:\\Users\\", manifest_text)

    def test_html_is_offline_only(self):
        external_patterns = [
            r"<script[^>]+src=",
            r"<link[^>]+href=",
            r"<img[^>]+src=",
            r"<iframe",
            r"fetch\s*\(",
            r"XMLHttpRequest",
            r"cdn\.",
            r"unpkg",
            r"jsdelivr",
        ]
        for pattern in external_patterns:
            with self.subTest(pattern=pattern):
                self.assertIsNone(re.search(pattern, self.html, flags=re.IGNORECASE))
        # The SVG namespace URI is an identifier, not a fetched dependency.  It is
        # the only URL-like string permitted in the file.
        urls = re.findall(r"https?://[^\"'\s<>]+", self.html)
        self.assertTrue(all(url == "http://www.w3.org/2000/svg" for url in urls), urls)

    def test_html_contains_required_interactions(self):
        for token in (
            "<canvas",
            "Start 30 s judge demo",
            "Cancel demo",
            "Replay demo",
            "Export SVG frame",
            "velocityRatio",
            "torque ratio",
        ):
            with self.subTest(token=token):
                self.assertIn(token, self.html)

    def test_html_accessibility_and_motion_hardening(self):
        for token in (
            "prefers-reduced-motion: reduce",
            "configureCanvases",
            "button:focus-visible",
            'role="img"',
            "aria-label=\"Animated plan-view mathematical render",
            "aria-label=\"Line plot of speed ratio",
        ):
            with self.subTest(token=token):
                self.assertIn(token, self.html)


if __name__ == "__main__":
    unittest.main()
