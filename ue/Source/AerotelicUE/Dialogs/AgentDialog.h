#pragma once

#include "CoreMinimal.h"

// Model > Agent... (2026-12-08; one assistant since 2026-12-09): the
// Aerotelic assistant inside the application. A chat window -- transcript,
// input box, Send -- over a child process running tools/agent_server.py
// (the general agent, tools/agent_general.py: the Claude Agent SDK over the
// repository with the briefing, the domain tools, and the live-scene tools
// this window answers from the document) with pipes, JSON lines both ways.
// Authoring a wing and diagnosing a run are tools of that one assistant,
// chosen by the model from the request, not modes of the window.
//
// One window at a time. `InitialMessage`, when given, is placed in the
// input box (the Optimization dialog's Diagnose... button seeds "diagnose
// the run at <folder>") for the user to send or edit. The python is the
// diagnostic venv's (AEROTELIC_AGENT_PYTHON, else ..\..\aerotelic_opt\
// diag_venv relative to the ue folder, else the WingDesigner interpreter,
// which then reports that the SDK is missing). The API key as the tools
// find it.
void ShowAerotelicAgentDialog(TFunction<void(const FText&)> Status, const FString& InitialMessage = FString());
