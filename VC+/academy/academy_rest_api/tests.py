from django.test import override_settings
from django.urls import reverse
from rest_framework import status
from rest_framework.test import APITestCase

from exercises.models import Exercise


@override_settings(ROOT_URLCONF="academy.academy_rest_api.urls")
class ExerciseAPITests(APITestCase):
    def test_anonymous_list_exposes_public_fields_only(self):
        exercise = Exercise.objects.create(
            exercise_id="line", name="Follow the line", description="Track a line"
        )
        response = self.client.get(reverse("exercise-list"))
        self.assertEqual(response.status_code, status.HTTP_200_OK)
        self.assertEqual(
            response.json(),
            [{
                "exercise_id": "line",
                "name": "Follow the line",
                "description": "Track a line",
                "assets": exercise.assets,
                "tags": exercise.tags,
                "status": "ACTIVE",
            }],
        )

    def test_anonymous_users_cannot_create_exercises(self):
        response = self.client.post(
            reverse("exercise-list"),
            {"exercise_id": "line", "name": "Follow", "description": "Track a line"},
            format="json",
        )
        self.assertEqual(response.status_code, status.HTTP_403_FORBIDDEN)
        self.assertFalse(Exercise.objects.exists())
