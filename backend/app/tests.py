import json
import sys
import tempfile
from io import BytesIO
from pathlib import Path
from unittest import skipUnless
from unittest.mock import patch
from zipfile import ZipFile

from django.conf import settings
from django.test import SimpleTestCase, override_settings
from django.urls import reverse

from synthesis.synthesis import get_number_or_default, synthesize

# Input ports of a custom block are identified by the 36 character UUID of the inner input block.
INPUT_PORT_ID = '11111111-1111-4111-8111-111111111111'


def code_block(block_id, code='', **data):
    return {'id': block_id, 'type': 'basic.code', 'data': {'code': code, **data}}


def constant_block(block_id, name, value):
    return {'id': block_id, 'type': 'basic.constant', 'data': {'name': name, 'value': value}}


def wire(source, source_port, target, target_port):
    return {
        'source': {'block': source, 'port': source_port},
        'target': {'block': target, 'port': target_port},
    }


def project(name='Demo', blocks=(), wires=(), dependencies=None, version='1.0.0'):
    '''Build a .vc3 project. Custom blocks (dependencies) share the same structure.'''
    return {
        'version': '3.0',
        'package': {'name': name, 'version': version},
        'design': {'graph': {'blocks': list(blocks), 'wires': list(wires)}},
        'dependencies': dependencies or {},
    }


class TempDirMixin:
    def make_temp_dir(self):
        temp_dir = tempfile.TemporaryDirectory()
        self.addCleanup(temp_dir.cleanup)
        return Path(temp_dir.name)


class SynthesisMixin(TempDirMixin):
    '''Serve a tiny static directory, so that tests neither need collectstatic
    nor compress the bundled model weights.'''

    def setUp(self):
        super().setUp()
        static_root = self.make_temp_dir()
        (static_root / 'synthesis' / 'lib').mkdir(parents=True)
        (static_root / 'synthesis' / 'main.py').write_text('# main')
        (static_root / 'synthesis' / 'lib' / 'utils.py').write_text('# utils')
        static_settings = override_settings(STATIC_ROOT=str(static_root))
        static_settings.enable()
        self.addCleanup(static_settings.disable)


class BuildViewTests(SynthesisMixin, SimpleTestCase):
    def test_valid_project_returns_zip(self):
        data = project(blocks=[code_block('a', 'print("hi")')])

        response = self.client.post(reverse('build'), data, content_type='application/json')

        self.assertEqual(response.status_code, 200)
        self.assertIn('attachment', response['Content-Disposition'])
        self.assertIn('Demo.zip', response['Content-Disposition'])
        with ZipFile(BytesIO(b''.join(response.streaming_content))) as archive:
            self.assertEqual(archive.read('modules/Code_1.py').decode(), 'print("hi")')

    def test_invalid_json_returns_400(self):
        response = self.client.post(reverse('build'), '{not json', content_type='application/json')

        self.assertEqual(response.status_code, 400)


class DownloadViewTests(SimpleTestCase):
    def test_returns_status(self):
        response = self.client.get(reverse('download'))

        self.assertEqual(response.status_code, 200)
        self.assertEqual(response.json(), {'status': 'request received'})


class CustomBlocksTestCase(TempDirMixin, SimpleTestCase):
    '''Redirects BASE_DIR, so that the real custom_blocks directory is never touched.'''

    def setUp(self):
        super().setUp()
        base_dir = self.make_temp_dir()
        base_dir_setting = override_settings(BASE_DIR=base_dir)
        base_dir_setting.enable()
        self.addCleanup(base_dir_setting.disable)
        self.blocks_dir = base_dir / 'custom_blocks'


class InstallBlockViewTests(CustomBlocksTestCase):
    def install(self, data):
        return self.client.post(reverse('install_block'), data, content_type='application/json')

    def test_valid_block_is_saved(self):
        block = project(name='My Block 2')

        response = self.install(block)

        self.assertEqual(response.status_code, 200)
        self.assertEqual(response.json(), {'status': 'success', 'saved_as': 'My Block 2.vc3'})
        self.assertEqual(json.loads((self.blocks_dir / 'My Block 2.vc3').read_text()), block)

    def test_reinstalling_overwrites_existing_block(self):
        self.install(project(name='Blur', version='1.0.0'))
        self.install(project(name='Blur', version='2.0.0'))

        self.assertEqual([path.name for path in self.blocks_dir.iterdir()], ['Blur.vc3'])
        saved = json.loads((self.blocks_dir / 'Blur.vc3').read_text())
        self.assertEqual(saved['package']['version'], '2.0.0')

    def test_name_fallbacks(self):
        for data, expected in [
            ({'name': 'TopLevel'}, 'TopLevel.vc3'),
            ({'package': {'name': ''}, 'name': 'TopLevel'}, 'TopLevel.vc3'),
            ({}, 'Untitled.vc3'),
        ]:
            with self.subTest(data=data):
                self.assertEqual(self.install(data).json()['saved_as'], expected)

    def test_filename_is_sanitized(self):
        response = self.install({'name': '../../etc/pass_wd!'})

        self.assertEqual(response.json()['saved_as'], 'etcpasswd.vc3')
        written = [p for p in Path(settings.BASE_DIR).rglob('*') if p.is_file()]
        self.assertEqual(written, [self.blocks_dir / 'etcpasswd.vc3'])

    def test_malformed_json_returns_400(self):
        response = self.install('{not json')

        self.assertEqual(response.status_code, 400)
        self.assertFalse(self.blocks_dir.exists())


class InstalledBlocksViewTests(CustomBlocksTestCase):
    def installed(self):
        response = self.client.get(reverse('installed_blocks'))
        self.assertEqual(response.status_code, 200)
        return response.json()['blocks']

    def test_missing_directory(self):
        self.assertEqual(self.installed(), [])

    def test_empty_directory(self):
        self.blocks_dir.mkdir()

        self.assertEqual(self.installed(), [])

    def test_returns_only_vc3_files(self):
        self.blocks_dir.mkdir()
        (self.blocks_dir / 'A.vc3').write_text('{"name": "A"}')
        (self.blocks_dir / 'B.vc3').write_text('{"name": "B"}')
        (self.blocks_dir / 'notes.json').write_text('{"name": "ignored"}')

        self.assertCountEqual(self.installed(), [{'name': 'A'}, {'name': 'B'}])

    def test_corrupted_block_is_skipped(self):
        self.blocks_dir.mkdir()
        (self.blocks_dir / 'Good.vc3').write_text('{"name": "Good"}')
        (self.blocks_dir / 'Bad.vc3').write_text('{not json')

        with patch('builtins.print') as mock_print:
            self.assertEqual(self.installed(), [{'name': 'Good'}])

        self.assertIn('Bad.vc3', mock_print.call_args[0][0])


class SynthesizeTests(SynthesisMixin, SimpleTestCase):
    def synthesize(self, data):
        '''Return the zip name and a mapping of its file names to their contents.'''
        filename, file = synthesize(data)
        with ZipFile(file) as archive:
            return filename, {name: archive.read(name).decode() for name in archive.namelist()}

    def pip_requirements(self, code, name='Custom'):
        _, files = self.synthesize(project(dependencies={
            'dep': project(name=name, blocks=[code_block('inner', code)]),
        }))
        return files.get('requirements.txt', '').split()

    def test_archive_contents(self):
        filename, files = self.synthesize(project(blocks=[code_block('a', 'x = 1')]))

        self.assertEqual(filename, 'Demo.zip')
        self.assertEqual(set(files), {
            'main.py', 'lib/utils.py', 'modules/Code_1.py', 'data.json', 'logs/console.log', 'Demo.vc3',
        })
        self.assertEqual(files['main.py'], '# main')
        self.assertEqual(json.loads(files['Demo.vc3'])['package']['name'], 'Demo')

    def test_unnamed_project_uses_default_name(self):
        filename, files = self.synthesize(project(name=''))

        self.assertEqual(filename, 'Project.zip')
        self.assertIn('Project.vc3', files)

    def test_blocks_parameters_and_wires(self):
        connection = wire('speed', 'constant-out', 'a', 'Speed')
        _, files = self.synthesize(project(
            blocks=[
                code_block('a', frequency='10'),
                code_block('b', frequency=''),
                constant_block('speed', 'Speed', '5'),
            ],
            wires=[connection],
        ))

        self.assertEqual(json.loads(files['data.json']), {
            'blocks': {
                'a': {'name': 'Code_1', 'type': 'basic.code'},
                'b': {'name': 'Code_2', 'type': 'basic.code'},
            },
            'parameters': {'speed': [{'name': 'Speed', 'value': '5'}]},
            'synchronize_frequency': {'a': 10, 'b': 30},
            'wires': [connection],
        })

    def test_dependency_modules_are_numbered(self):
        _, files = self.synthesize(project(dependencies={
            'dep1': project(name='Blur', version='1.0.0', blocks=[code_block('x', 'first')]),
            'dep2': project(name='Blur', version='1.0.0', blocks=[code_block('y', 'second')]),
        }))

        self.assertEqual(files['modules/Blur1001.py'], 'first')
        self.assertEqual(files['modules/Blur1002.py'], 'second')

    def test_nested_dependencies_are_synthesized(self):
        inner = project(name='Inner', blocks=[code_block('x', 'nested')])
        _, files = self.synthesize(project(dependencies={
            'outer': project(name='Outer', dependencies={'inner': inner}),
        }))

        self.assertEqual(files['modules/Inner1001.py'], 'nested')

    def test_wire_into_custom_block_reaches_its_code(self):
        custom_block = project(
            name='Custom',
            blocks=[{'id': INPUT_PORT_ID, 'type': 'basic.input', 'data': {}}, code_block('inner')],
            wires=[wire(INPUT_PORT_ID, 'input-out', 'inner', 'In')],
        )
        _, files = self.synthesize(project(
            blocks=[code_block('a')],
            wires=[wire('a', 'Out', 'instance', INPUT_PORT_ID)],
            dependencies={'dep': custom_block},
        ))

        self.assertEqual(json.loads(files['data.json'])['wires'], [wire('a', 'Out', 'inner', 'In')])

    def test_requirements_from_imports(self):
        self.assertCountEqual(
            self.pip_requirements('import cv2\nfrom PIL import Image\nimport scipy.ndimage'),
            ['opencv-python', 'Pillow', 'scipy'],
        )

    def test_requirements_of_known_blocks(self):
        self.assertCountEqual(self.pip_requirements('', name='Blur'), ['opencv-python', 'numpy'])

    @skipUnless(hasattr(sys, 'stdlib_module_names'), 'needs sys.stdlib_module_names (Python 3.10+)')
    def test_requirements_exclude_standard_library(self):
        self.assertEqual(self.pip_requirements('import os\nfrom time import sleep'), [])

    def test_unparsable_code_is_still_bundled(self):
        with patch('builtins.print') as mock_print:
            _, files = self.synthesize(project(dependencies={
                'dep': project(name='Broken', blocks=[code_block('x', 'def (')]),
            }))

        self.assertEqual(files['modules/Broken1001.py'], 'def (')
        self.assertNotIn('requirements.txt', files)
        self.assertIn('Broken', mock_print.call_args[0][0])


class GetNumberOrDefaultTests(SimpleTestCase):
    def test_conversion(self):
        self.assertEqual(get_number_or_default('12.5', 30), 12.5)
        self.assertEqual(get_number_or_default('fast', 30), 30)
