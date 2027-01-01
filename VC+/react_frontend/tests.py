from unittest.mock import patch

from django.test import SimpleTestCase, override_settings
from django.urls import reverse


@override_settings(ROOT_URLCONF="react_frontend.urls")
class FrontendTests(SimpleTestCase):
    @patch("webpack_loader.utils.get_as_tags")
    def test_exercises_page_mounts_react_with_index_bundles(self, get_tags):
        # Render the real templates without needing a webpack build.
        get_tags.side_effect = lambda bundle, extension, **kwargs: [f"{bundle}.{extension}"]
        response = self.client.get(reverse("exercises"))
        self.assertTemplateUsed(response, "react_frontend/index.html")
        self.assertContains(response, '<div id="app" class="app"></div>', html=True)
        self.assertContains(response, "index.css")
        self.assertContains(response, "index.js")
