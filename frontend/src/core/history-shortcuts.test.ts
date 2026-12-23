import { getHistoryAction, isEditableTarget, ShortcutEvent } from './history-shortcuts';

const key = (k: string, mods: Partial<ShortcutEvent> = {}): ShortcutEvent => ({
    key: k, ctrlKey: false, metaKey: false, shiftKey: false, altKey: false, ...mods
});

describe('getHistoryAction', () => {

    test('Ctrl+Z and Cmd+Z undo', () => {
        expect(getHistoryAction(key('z', { ctrlKey: true }))).toBe('undo');
        expect(getHistoryAction(key('z', { metaKey: true }))).toBe('undo');
    });

    test('Ctrl+Shift+Z and Ctrl+Y redo', () => {
        expect(getHistoryAction(key('Z', { ctrlKey: true, shiftKey: true }))).toBe('redo');
        expect(getHistoryAction(key('z', { metaKey: true, shiftKey: true }))).toBe('redo');
        expect(getHistoryAction(key('y', { ctrlKey: true }))).toBe('redo');
    });

    test('other keys are ignored', () => {
        expect(getHistoryAction(key('z'))).toBeNull();
        expect(getHistoryAction(key('z', { shiftKey: true }))).toBeNull();
        expect(getHistoryAction(key('z', { ctrlKey: true, altKey: true }))).toBeNull();
        expect(getHistoryAction(key('y', { ctrlKey: true, shiftKey: true }))).toBeNull();
        expect(getHistoryAction(key('s', { ctrlKey: true }))).toBeNull();
    });
});

describe('isEditableTarget', () => {

    test('text fields keep their own undo', () => {
        expect(isEditableTarget(document.createElement('input'))).toBe(true);
        expect(isEditableTarget(document.createElement('textarea'))).toBe(true);
        const monaco = document.createElement('div');
        monaco.className = 'monaco-editor';
        const inner = document.createElement('div');
        monaco.appendChild(inner);
        document.body.appendChild(monaco);
        expect(isEditableTarget(inner)).toBe(true);
        document.body.removeChild(monaco);
    });

    test('canvas and body are not editable', () => {
        expect(isEditableTarget(document.body)).toBe(false);
        expect(isEditableTarget(document.createElement('div'))).toBe(false);
        expect(isEditableTarget(null)).toBe(false);
    });
});
