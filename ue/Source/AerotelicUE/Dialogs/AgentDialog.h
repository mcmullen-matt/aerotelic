#pragma once

#include "CoreMinimal.h"

// Model > Agent... (2026-12-08): the language-model agents inside the
// application. A chat window -- transcript, input box, Send -- over a child
// process running tools/agent_server.py with pipes (JSON lines both ways):
//
//   Author a wing   the wing-authoring agent (tools/wing_author.py): an
//                   English description -> a wing built and measured; the
//                   accepted wing is added to the open document as a new
//                   entity; follow-ups continue the same conversation.
//   Diagnose a run  the optimisation diagnostician (tools/diagnose.py) on a
//                   run folder (the Optimization dialog's output by default);
//                   each message is a question, the report comes back as the
//                   transcript and a diagnosis_<time>.md beside the run.
//
// One window at a time. `Mode` is "author" or "diagnose"; `RunFolder` seeds
// the diagnose mode's folder. The python is the diagnostic venv's
// (AEROTELIC_AGENT_PYTHON, else ..\..\aerotelic_opt\diag_venv relative to the
// ue folder, else the WingDesigner interpreter, which then reports that the
// Anthropic SDK is missing). The API key as the tools find it.
// `Mode` is "general" (the default: the general assistant), "author" or "diagnose".
void ShowAerotelicAgentDialog(TFunction<void(const FText&)> Status, const FString& Mode = TEXT("general"), const FString& RunFolder = FString());
