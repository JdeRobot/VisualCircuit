from pathlib import Path
from tempfile import TemporaryDirectory

from django.test import SimpleTestCase

from .models import Exercise
from .views import get_directories_in_folder


class ProjectTests(SimpleTestCase):
    def test_only_projects_directly_under_users_are_listed(self):
        with TemporaryDirectory() as folder:
            root = Path(folder)
            (root / "alice" / "robot" / "metadata").mkdir(parents=True)
            (root / "bob" / "demo").mkdir(parents=True)
            (root / "alice" / "notes.txt").touch()
            self.assertCountEqual(
                get_directories_in_folder(folder),
                [str(root / "alice" / "robot"), str(root / "bob" / "demo")],
            )

    def test_context_keeps_exercise_id_and_decodes_configuration(self):
        exercise = Exercise(
            exercise_id="line",
            assets='{"statics": ["map.png"]}',
            configuration='{"launch": {"world": "track"}}',
        )
        context = exercise.context
        self.assertEqual(context["exercise_id"], "line")
        self.assertEqual(context["exercise_config"]["launch"], {"world": "track"})
        self.assertEqual(context["statics"], ["map.png"])
        self.assertEqual(context["indexs"], [])
