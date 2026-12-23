import { useEffect } from "react";
import Editor from "./editor";

export type HistoryAction = 'undo' | 'redo';

/**
 * Minimal shape of a keyboard event needed to detect the shortcuts.
 */
export interface ShortcutEvent {
    key: string;
    ctrlKey: boolean;
    metaKey: boolean;
    shiftKey: boolean;
    altKey: boolean;
}

/**
 * Map a key press to an undo / redo action.
 * Ctrl+Z (Cmd+Z on Mac) undoes, Ctrl+Shift+Z and Ctrl+Y redo.
 * @returns The action, or null if the key press is not an undo / redo shortcut
 */
export const getHistoryAction = (event: ShortcutEvent): HistoryAction | null => {
    if (!(event.ctrlKey || event.metaKey) || event.altKey) {
        return null;
    }
    const key = (event.key || '').toLowerCase();
    if (key === 'z') {
        return event.shiftKey ? 'redo' : 'undo';
    }
    if (key === 'y' && !event.shiftKey) {
        return 'redo';
    }
    return null;
}

/**
 * Whether the event target is a text field. Those keep their own undo (e.g. the code editor),
 * so the circuit history must not react to their shortcuts.
 */
export const isEditableTarget = (target: EventTarget | null): boolean => {
    if (!target || !(target instanceof HTMLElement)) {
        return false;
    }
    const tag = target.tagName;
    if (tag === 'INPUT' || tag === 'TEXTAREA' || tag === 'SELECT' || target.isContentEditable) {
        return true;
    }
    return !!target.closest('.monaco-editor');
}

/**
 * Whether a dialog (block creation, project info...) is open. The circuit must not change under it.
 */
const isDialogOpen = (): boolean => {
    return !!document.querySelector('[role="dialog"]');
}

/**
 * Hook which connects the editor history to the document:
 * - Ctrl+Z / Ctrl+Shift+Z / Ctrl+Y run undo / redo.
 * - After every mouse up (move, link, unlink...) and Delete key press, the circuit is checked and a
 *   history step is recorded if it changed.
 * @param editor Editor instance
 */
export const useHistoryShortcuts = (editor: Editor) => {
    useEffect(() => {
        // Run after the diagram library has handled the same event.
        const scheduleCheckpoint = () => {
            setTimeout(() => editor.checkpoint(), 0);
        };

        const onKeyDown = (event: KeyboardEvent) => {
            const action = getHistoryAction(event);
            if (!action || isEditableTarget(event.target) || isDialogOpen()) {
                return;
            }
            event.preventDefault();
            if (action === 'undo') {
                editor.undo();
            } else {
                editor.redo();
            }
        };

        const onKeyUp = (event: KeyboardEvent) => {
            if (event.key === 'Delete' && !isEditableTarget(event.target)) {
                scheduleCheckpoint();
            }
        };

        document.addEventListener('keydown', onKeyDown);
        document.addEventListener('keyup', onKeyUp);
        document.addEventListener('mouseup', scheduleCheckpoint);
        return () => {
            document.removeEventListener('keydown', onKeyDown);
            document.removeEventListener('keyup', onKeyUp);
            document.removeEventListener('mouseup', scheduleCheckpoint);
        };
    }, [editor]);
}
